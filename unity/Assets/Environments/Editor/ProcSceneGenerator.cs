// Poly Haven（CC0）の HDRI と小物・家具を、シード付きの乱数で配置したシーンを生成する Editor 補助。
// アセット実ファイルは Assets/ExternalAssets/PolyHaven/ に置かれている前提で、
// 部屋は DiffDriveRoomBuilder の既定寸法を使う。
// 配置するアセットは環境変数 PROC_SCENE_POOL で選ぶ（props = 小物のみ（既定）/ furniture = 家具のみ / all = 両方）。
// 家具は壁際に正面を部屋の内側へ向けて置き、小物はその後に空いた場所へ置く。
// 同じシードと同じ条件なら、配置とレイアウト記録（JSON）は毎回同じになる。
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using Robots.DiffDrive.Room;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace Robots.Environments.Editor
{
    public static class ProcSceneGenerator
    {
        const string AssetRoot = "Assets/ExternalAssets/PolyHaven";
        const string HdriPath = AssetRoot + "/empty_warehouse_01/empty_warehouse_01_2k.hdr";
        const string EnvironmentsFolder = "Assets/Environments";
        const string ScenesFolder = EnvironmentsFolder + "/Scenes";
        const string MaterialsFolder = EnvironmentsFolder + "/Materials";
        const string LayoutsFolder = EnvironmentsFolder + "/Layouts";
        const string SkyboxMaterialPath = ScenesFolder + "/ProcSceneSkybox.mat";
        const string PreviewCameraName = "PreviewCamera";
        const int PreviewWidth = 1280;
        const int PreviewHeight = 720;

        const string SeedVariable = "PROC_SCENE_SEED";
        const string ScenePathVariable = "PROC_SCENE_PATH";
        const string LayoutPathVariable = "PROC_LAYOUT_PATH";
        const string PreviewPathVariable = "PROC_SCENE_PREVIEW_PATH";
        const string PoolVariable = "PROC_SCENE_POOL";
        const string PropsPool = "props";
        const string FurniturePool = "furniture";
        const string AllPool = "all";
        const int DefaultSeed = 1234;
        const string DefaultScenePath = ScenesFolder + "/ProcScene.unity";
        const string DefaultPreviewPath = "/tmp/proc_scene_preview.jpg";

        // 配置条件。長さはすべて [m]。
        const double AreaHalfExtent = 1.6;
        const double WallLimit = 1.95;
        const double MinGap = 0.15;
        const int MaxAttempts = 100;
        const double KeepOutRadius = 0.5;
        // 家具の AABB を使う判定で許す浮動小数の誤差。
        const double Tolerance = 1e-9;

        enum AssetKind
        {
            Prop,
            Furniture,
        }

        // テクスチャ名は ID と大文字小文字が違うもの（ArmChair_01）があるため、ID から組み立てない。
        sealed class AssetDefinition
        {
            public readonly string id;
            public readonly AssetKind kind;
            public readonly int minCount;
            public readonly int maxCount;
            public readonly float metallic;
            public readonly float glossiness;
            public readonly string diffuse;
            public readonly string normal;

            public AssetDefinition(
                string id,
                AssetKind kind,
                int minCount,
                int maxCount,
                float metallic,
                float glossiness,
                string diffuse,
                string normal)
            {
                this.id = id;
                this.kind = kind;
                this.minCount = minCount;
                this.maxCount = maxCount;
                this.metallic = metallic;
                this.glossiness = glossiness;
                this.diffuse = diffuse;
                this.normal = normal;
            }
        }

        // 順序は乱数の呼び出し順になるため、入れ替えると同じシードでも配置が変わる。
        static readonly AssetDefinition[] PropAssets =
        {
            new AssetDefinition("cardboard_box_01", AssetKind.Prop, 1, 4, 0.0f, 0.25f,
                "cardboard_box_01_diff_1k.jpg", "cardboard_box_01_nor_gl_1k.jpg"),
            new AssetDefinition("barrel_03", AssetKind.Prop, 0, 3, 0.55f, 0.45f,
                "barrel_03_diff_1k.jpg", "barrel_03_nor_gl_1k.jpg"),
            new AssetDefinition("metal_jerrycan", AssetKind.Prop, 0, 3, 0.65f, 0.5f,
                "metal_jerrycan_diff_1k.jpg", "metal_jerrycan_nor_gl_1k.jpg"),
            new AssetDefinition("metal_toolbox", AssetKind.Prop, 0, 3, 0.65f, 0.5f,
                "metal_toolbox_diff_1k.jpg", "metal_toolbox_nor_gl_1k.jpg"),
        };

        static readonly AssetDefinition[] FurnitureAssets =
        {
            new AssetDefinition("Sofa_01", AssetKind.Furniture, 0, 1, 0.0f, 0.15f,
                "Sofa_01_diff_1k.jpg", "Sofa_01_nor_gl_1k.jpg"),
            new AssetDefinition("ArmChair_01", AssetKind.Furniture, 0, 2, 0.0f, 0.15f,
                "Armchair_01_diff_1k.jpg", "Armchair_01_nor_gl_1k.jpg"),
            new AssetDefinition("CoffeeTable_01", AssetKind.Furniture, 0, 1, 0.0f, 0.35f,
                "CoffeeTable_01_diff_1k.jpg", "CoffeeTable_01_nor_gl_1k.jpg"),
            new AssetDefinition("Ottoman_01", AssetKind.Furniture, 0, 2, 0.0f, 0.15f,
                "Ottoman_01_diff_1k.jpg", "Ottoman_01_nor_gl_1k.jpg"),
            new AssetDefinition("dining_chair_02", AssetKind.Furniture, 0, 2, 0.0f, 0.35f,
                "dining_chair_02_diff_1k.jpg", "dining_chair_02_nor_gl_1k.jpg"),
            new AssetDefinition("wooden_crate_01", AssetKind.Furniture, 0, 2, 0.0f, 0.25f,
                "wooden_crate_01_diff_1k.jpg", "wooden_crate_01_nor_gl_1k.jpg"),
        };

        // 家具を寄せる壁。番号は乱数で引く値で、yawDeg は正面（yaw 0 で +Z）が部屋の内側を向く角度。
        static readonly (string name, double yawDeg)[] Walls =
        {
            ("-z", 0.0),
            ("+z", 180.0),
            ("-x", 90.0),
            ("+x", 270.0),
        };

        // 配置結果。座標は最終的な bounds の中心。
        struct Placement
        {
            public double x;
            public double z;
            public double yawDeg;
            // 以下は家具だけが持つ。小物では wall が null。
            public string wall;
            public double halfX;
            public double halfZ;
        }

        sealed class AssetLayout
        {
            public string id;
            public AssetKind kind;
            public int requested;
            public double footprintRadius;
            public readonly List<Placement> placed = new List<Placement>();
            public int unplaced;
        }

        static string ModelPath(string id) => $"{AssetRoot}/{id}/{id}_1k.fbx";
        static string TexturePath(string id, string fileName) => $"{AssetRoot}/{id}/{fileName}";

        [MenuItem("Robots/Environments/Build procedural scene")]
        public static void BuildProceduralScene()
        {
            if (!TryReadSeed(out int seed))
            {
                Fail(SeedVariable + " が整数ではありません: " + System.Environment.GetEnvironmentVariable(SeedVariable));
                return;
            }
            string pool = ReadVariable(PoolVariable, PropsPool);
            var assets = SelectAssets(pool);
            if (assets == null)
            {
                Fail($"{PoolVariable} は {PropsPool} / {FurniturePool} / {AllPool} のいずれかを指定してください: {pool}");
                return;
            }
            // 小物のみ以外は、小物のみの生成結果を上書きしないよう、既定の出力先にプール名を付ける。
            string suffix = pool == PropsPool ? "" : "_" + pool;
            string scenePath = ReadVariable(
                ScenePathVariable,
                pool == PropsPool ? DefaultScenePath : $"{ScenesFolder}/ProcScene{suffix}.unity");
            string layoutPath = ResolveLayoutPath(ReadVariable(
                LayoutPathVariable,
                $"{LayoutsFolder}/proc_layout_seed_{seed.ToString(CultureInfo.InvariantCulture)}{suffix}.json"));

            var missing = FindMissingAssets(assets);
            if (missing.Count > 0)
            {
                Fail("必要なアセットが読み込めません:\n" + string.Join("\n", missing));
                return;
            }

            // 手動実行では、開いているシーンの未保存の変更を黙って捨てない。
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
                return;

            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            EnsureFolder(EnvironmentsFolder, "Scenes");
            EnsureFolder(EnvironmentsFolder, "Materials");
            EnsureFolder(EnvironmentsFolder, "Layouts");

            DiffDriveRoomBuilder.Build(DiffDriveRoomDimensions.BuilderDefaults);
            SetUpSkybox();
            var materials = CreatePropMaterials(assets);
            var layouts = PlaceProps(seed, assets, materials);
            CreatePreviewCamera();
            CreateDirectionalLight();

            AssetDatabase.SaveAssets();
            if (!EditorSceneManager.SaveScene(scene, scenePath))
            {
                Fail("シーンを保存できません: " + scenePath);
                return;
            }
            WriteLayout(layoutPath, seed, pool, assets, layouts);
            Debug.Log($"[Environments] procedural scene saved: seed={seed} pool={pool} scene={scenePath} layout={layoutPath}");
        }

        /// <summary>
        /// 保存済みの生成シーンを PreviewCamera から撮影して JPEG に書き出す。
        /// 描画するため、batchmode では -nographics を付けずに実行する。
        /// </summary>
        public static void CaptureProceduralPreview()
        {
            string scenePath = ReadVariable(ScenePathVariable, DefaultScenePath);
            if (!File.Exists(scenePath))
            {
                Fail("生成シーンがありません。先に BuildProceduralScene を実行してください: " + scenePath);
                return;
            }
            EditorSceneManager.OpenScene(scenePath, OpenSceneMode.Single);

            var cameraObject = GameObject.Find(PreviewCameraName);
            var camera = cameraObject != null ? cameraObject.GetComponent<Camera>() : null;
            if (camera == null)
            {
                Fail(PreviewCameraName + " の Camera が見つかりません");
                return;
            }

            string outputPath = ReadVariable(PreviewPathVariable, DefaultPreviewPath);

            var renderTexture = new RenderTexture(PreviewWidth, PreviewHeight, 24);
            var image = new Texture2D(PreviewWidth, PreviewHeight, TextureFormat.RGB24, false);
            var previousActive = RenderTexture.active;
            try
            {
                camera.targetTexture = renderTexture;
                camera.Render();
                RenderTexture.active = renderTexture;
                image.ReadPixels(new Rect(0, 0, PreviewWidth, PreviewHeight), 0, 0);
                image.Apply();
                File.WriteAllBytes(outputPath, image.EncodeToJPG(90));
            }
            finally
            {
                camera.targetTexture = null;
                RenderTexture.active = previousActive;
                Object.DestroyImmediate(renderTexture);
                Object.DestroyImmediate(image);
            }
            Debug.Log("[Environments] preview written: " + outputPath);
        }

        static void Fail(string message)
        {
            Debug.LogError("[Environments] " + message);
            if (Application.isBatchMode) EditorApplication.Exit(1);
        }

        static string ReadVariable(string name, string defaultValue)
        {
            string value = System.Environment.GetEnvironmentVariable(name);
            return string.IsNullOrEmpty(value) ? defaultValue : value;
        }

        static bool TryReadSeed(out int seed)
        {
            string value = ReadVariable(SeedVariable, DefaultSeed.ToString(CultureInfo.InvariantCulture));
            return int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out seed);
        }

        // "Assets/" で始まるパスはプロジェクトルート相対、それ以外は絶対パスとして扱う。
        static string ResolveLayoutPath(string path)
        {
            if (!path.StartsWith("Assets/", System.StringComparison.Ordinal)) return path;
            return Path.Combine(Path.GetDirectoryName(Application.dataPath), path);
        }

        // 有効なアセット列を返す。未知のプール名なら null。
        // 家具を先に配置するため、all では家具 → 小物の順に並べる。
        static AssetDefinition[] SelectAssets(string pool)
        {
            switch (pool)
            {
                case PropsPool:
                    return PropAssets;
                case FurniturePool:
                    return FurnitureAssets;
                case AllPool:
                    var all = new List<AssetDefinition>(FurnitureAssets);
                    all.AddRange(PropAssets);
                    return all.ToArray();
                default:
                    return null;
            }
        }

        static List<string> FindMissingAssets(AssetDefinition[] assets)
        {
            var missing = new List<string>();
            if (AssetDatabase.LoadAssetAtPath<Texture2D>(HdriPath) == null) missing.Add(HdriPath);
            foreach (var asset in assets)
            {
                string modelPath = ModelPath(asset.id);
                string diffusePath = TexturePath(asset.id, asset.diffuse);
                string normalPath = TexturePath(asset.id, asset.normal);
                if (AssetDatabase.LoadAssetAtPath<GameObject>(modelPath) == null) missing.Add(modelPath);
                if (AssetDatabase.LoadAssetAtPath<Texture2D>(diffusePath) == null) missing.Add(diffusePath);
                if (AssetDatabase.LoadAssetAtPath<Texture2D>(normalPath) == null) missing.Add(normalPath);
            }
            return missing;
        }

        static void EnsureFolder(string parent, string name)
        {
            if (!AssetDatabase.IsValidFolder(parent + "/" + name))
                AssetDatabase.CreateFolder(parent, name);
        }

        static Material LoadOrCreateMaterial(string path, string shaderName)
        {
            var shader = Shader.Find(shaderName);
            var material = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (material == null)
            {
                material = new Material(shader);
                AssetDatabase.CreateAsset(material, path);
            }
            else
            {
                material.shader = shader;
            }
            return material;
        }

        static void SetUpSkybox()
        {
            var material = LoadOrCreateMaterial(SkyboxMaterialPath, "Skybox/Panoramic");
            material.SetTexture("_MainTex", AssetDatabase.LoadAssetAtPath<Texture2D>(HdriPath));
            material.SetFloat("_Exposure", 1.0f);
            material.SetFloat("_Rotation", 0f);
            EditorUtility.SetDirty(material);

            RenderSettings.skybox = material;
            RenderSettings.ambientMode = AmbientMode.Skybox;
            DynamicGI.UpdateEnvironment();
        }

        static Dictionary<string, Material> CreatePropMaterials(AssetDefinition[] assets)
        {
            var materials = new Dictionary<string, Material>();
            foreach (var asset in assets)
            {
                string normalPath = TexturePath(asset.id, asset.normal);
                EnsureNormalMapImport(normalPath);

                var material = LoadOrCreateMaterial($"{MaterialsFolder}/{asset.id}.mat", "Standard");
                material.mainTexture = AssetDatabase.LoadAssetAtPath<Texture2D>(TexturePath(asset.id, asset.diffuse));
                material.SetTexture("_BumpMap", AssetDatabase.LoadAssetAtPath<Texture2D>(normalPath));
                material.EnableKeyword("_NORMALMAP");
                material.SetFloat("_Metallic", asset.metallic);
                material.SetFloat("_Glossiness", asset.glossiness);
                EditorUtility.SetDirty(material);
                materials.Add(asset.id, material);
            }
            return materials;
        }

        // jpg は通常のテクスチャとして取り込まれるため、法線マップとして取り込み直す。
        static void EnsureNormalMapImport(string path)
        {
            var importer = AssetImporter.GetAtPath(path) as TextureImporter;
            if (importer == null || importer.textureType == TextureImporterType.NormalMap) return;
            importer.textureType = TextureImporterType.NormalMap;
            importer.SaveAndReimport();
        }

        // 乱数の呼び出し順を変えると同じシードでも配置が変わる。順序は次のとおり。
        //   全アセットの個数
        //   → 家具の個体ごとに、壁と壁沿いの位置の試行
        //   → 小物の個体ごとに、x, z の試行と採用時の yaw
        // assets は家具が小物より先に並んでいる前提。
        static List<AssetLayout> PlaceProps(int seed, AssetDefinition[] assets, Dictionary<string, Material> materials)
        {
            var props = new GameObject("Props").transform;
            var random = new System.Random(seed);

            var layouts = new List<AssetLayout>();
            foreach (var asset in assets)
            {
                layouts.Add(new AssetLayout
                {
                    id = asset.id,
                    kind = asset.kind,
                    requested = random.Next(asset.minCount, asset.maxCount + 1),
                });
            }

            // 配置済みの全小物（アセットをまたぐ）の中心と占有半径。
            var occupied = new List<(double x, double z, double radius)>();
            // 配置済みの全家具の AABB（中心と半分の大きさ）。
            var furniture = new List<(double x, double z, double halfX, double halfZ)>();
            foreach (var layout in layouts)
            {
                // 個数が 0 でも記録に残すため、占有半径はアセットごとに必ず求める。
                var size = MeasureSize(layout.id);
                layout.footprintRadius = FootprintRadius(size);

                for (int i = 0; i < layout.requested; i++)
                {
                    if (layout.kind == AssetKind.Furniture)
                        PlaceFurnitureItem(random, props, materials, layout, size, furniture);
                    else
                        PlacePropItem(random, props, materials, layout, occupied, furniture);
                }
            }
            return layouts;
        }

        static void PlacePropItem(
            System.Random random,
            Transform parent,
            Dictionary<string, Material> materials,
            AssetLayout layout,
            List<(double x, double z, double radius)> occupied,
            List<(double x, double z, double halfX, double halfZ)> furniture)
        {
            if (!TryFindPosition(random, layout.footprintRadius, occupied, furniture, out double x, out double z))
            {
                layout.unplaced++;
                return;
            }
            double yaw = random.NextDouble() * 360.0;
            occupied.Add((x, z, layout.footprintRadius));

            var instance = PlaceProp(parent, layout.id, materials, x, z, (float)yaw);
            var center = CombinedBounds(instance).center;
            layout.placed.Add(new Placement { x = center.x, z = center.z, yawDeg = yaw });
        }

        // size は回転前の bounds の大きさ。向きは壁で決まるため、yaw は乱数で引かない。
        static void PlaceFurnitureItem(
            System.Random random,
            Transform parent,
            Dictionary<string, Material> materials,
            AssetLayout layout,
            Vector3 size,
            List<(double x, double z, double halfX, double halfZ)> furniture)
        {
            if (!TryFindWallPosition(random, size, furniture, out int wall, out double x, out double z))
            {
                layout.unplaced++;
                return;
            }
            var (wallName, yaw) = Walls[wall];

            var instance = PlaceProp(parent, layout.id, materials, x, z, (float)yaw);
            var bounds = CombinedBounds(instance);
            var placement = new Placement
            {
                x = bounds.center.x,
                z = bounds.center.z,
                yawDeg = yaw,
                wall = wallName,
                halfX = bounds.size.x / 2.0,
                halfZ = bounds.size.z / 2.0,
            };
            furniture.Add((placement.x, placement.z, placement.halfX, placement.halfZ));
            layout.placed.Add(placement);
        }

        static bool TryFindWallPosition(
            System.Random random,
            Vector3 size,
            List<(double x, double z, double halfX, double halfZ)> furniture,
            out int wall,
            out double x,
            out double z)
        {
            for (int attempt = 0; attempt < MaxAttempts; attempt++)
            {
                wall = random.Next(0, 4);
                double along = random.NextDouble();

                // 0, 1 は ±z の壁、2, 3 は ±x の壁。±x の壁では 90 度回すため幅と奥行きが入れ替わる。
                bool onZWall = wall < 2;
                double halfX = (onZWall ? size.x : size.z) / 2.0;
                double halfZ = (onZWall ? size.z : size.x) / 2.0;
                double side = wall == 0 || wall == 2 ? -1.0 : 1.0;
                if (onZWall)
                {
                    x = (along * 2 - 1) * (WallLimit - halfX);
                    z = side * (WallLimit - halfZ);
                }
                else
                {
                    x = side * (WallLimit - halfX);
                    z = (along * 2 - 1) * (WallLimit - halfZ);
                }
                if (IsFurnitureFree((x, z, halfX, halfZ), furniture)) return true;
            }
            wall = 0;
            x = 0;
            z = 0;
            return false;
        }

        static bool IsFurnitureFree(
            (double x, double z, double halfX, double halfZ) candidate,
            List<(double x, double z, double halfX, double halfZ)> furniture)
        {
            if (System.Math.Abs(candidate.x) + candidate.halfX > WallLimit + Tolerance) return false;
            if (System.Math.Abs(candidate.z) + candidate.halfZ > WallLimit + Tolerance) return false;
            if (BoxDistance((0, 0, 0, 0), candidate) < KeepOutRadius - Tolerance) return false;
            foreach (var other in furniture)
            {
                if (BoxDistance(candidate, other) < MinGap - Tolerance) return false;
            }
            return true;
        }

        // 軸に平行な矩形どうしの最短距離。半分の大きさを 0 にすると点との距離になる。
        static double BoxDistance(
            (double x, double z, double halfX, double halfZ) a,
            (double x, double z, double halfX, double halfZ) b)
        {
            double dx = System.Math.Max(0.0, System.Math.Abs(a.x - b.x) - (a.halfX + b.halfX));
            double dz = System.Math.Max(0.0, System.Math.Abs(a.z - b.z) - (a.halfZ + b.halfZ));
            return System.Math.Sqrt(dx * dx + dz * dz);
        }

        static bool TryFindPosition(
            System.Random random,
            double radius,
            List<(double x, double z, double radius)> occupied,
            List<(double x, double z, double halfX, double halfZ)> furniture,
            out double x,
            out double z)
        {
            for (int attempt = 0; attempt < MaxAttempts; attempt++)
            {
                x = (random.NextDouble() * 2 - 1) * AreaHalfExtent;
                z = (random.NextDouble() * 2 - 1) * AreaHalfExtent;
                if (IsFree(x, z, radius, occupied, furniture)) return true;
            }
            x = 0;
            z = 0;
            return false;
        }

        static bool IsFree(
            double x,
            double z,
            double radius,
            List<(double x, double z, double radius)> occupied,
            List<(double x, double z, double halfX, double halfZ)> furniture)
        {
            if (System.Math.Sqrt(x * x + z * z) < KeepOutRadius + radius) return false;
            foreach (var other in occupied)
            {
                double dx = x - other.x;
                double dz = z - other.z;
                if (System.Math.Sqrt(dx * dx + dz * dz) < radius + other.radius + MinGap) return false;
            }
            foreach (var box in furniture)
            {
                if (BoxDistance((x, z, 0, 0), box) < radius + MinGap - Tolerance) return false;
            }
            return System.Math.Abs(x) + radius <= WallLimit && System.Math.Abs(z) + radius <= WallLimit;
        }

        // 既定の姿勢の bounds の大きさ。一時的な実体から測る。
        static Vector3 MeasureSize(string id)
        {
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(ModelPath(id));
            var instance = (GameObject)PrefabUtility.InstantiatePrefab(model);
            try
            {
                return CombinedBounds(instance).size;
            }
            finally
            {
                Object.DestroyImmediate(instance);
            }
        }

        // 既定の姿勢の bounds を水平面で囲む円の半径。Y 回転しても底面はこの円に収まる。
        static double FootprintRadius(Vector3 size)
        {
            return 0.5 * System.Math.Sqrt((double)size.x * size.x + (double)size.z * size.z);
        }

        /// <summary>
        /// FBX を1つ配置する。x,z は回転後の bounds の中心で、底面（bounds.min.y）は床（y=0）に合わせる。
        /// </summary>
        static GameObject PlaceProp(
            Transform parent,
            string id,
            Dictionary<string, Material> materials,
            double x,
            double z,
            float yaw)
        {
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(ModelPath(id));
            var instance = (GameObject)PrefabUtility.InstantiatePrefab(model);
            var transform = instance.transform;
            transform.SetParent(parent, false);
            transform.position = new Vector3((float)x, 0f, (float)z);

            foreach (var renderer in instance.GetComponentsInChildren<MeshRenderer>())
            {
                var slots = new Material[renderer.sharedMaterials.Length];
                for (int i = 0; i < slots.Length; i++) slots[i] = materials[id];
                renderer.sharedMaterials = slots;
                PrefabUtility.RecordPrefabInstancePropertyModifications(renderer);
            }

            // Collider は、Y回転で AABB が膨らむ前に求める。
            if (instance.GetComponentInChildren<Collider>() == null)
                AddBoxCollider(instance, CombinedBounds(instance));

            // FBX の取り込みで付く回転は保ったまま、ワールドの Y 軸まわりに回す。
            transform.rotation = Quaternion.Euler(0f, yaw, 0f) * transform.rotation;
            var bounds = CombinedBounds(instance);
            transform.position += new Vector3(
                (float)x - bounds.center.x,
                -bounds.min.y,
                (float)z - bounds.center.z);
            PrefabUtility.RecordPrefabInstancePropertyModifications(transform);
            return instance;
        }

        static Bounds CombinedBounds(GameObject target)
        {
            var renderers = target.GetComponentsInChildren<Renderer>();
            if (renderers.Length == 0)
                throw new System.InvalidOperationException(target.name + " に Renderer がありません");
            var bounds = renderers[0].bounds;
            for (int i = 1; i < renderers.Length; i++) bounds.Encapsulate(renderers[i].bounds);
            return bounds;
        }

        // BoxCollider はローカル座標で指定するため、ワールドの AABB の8頂点を変換する。
        static void AddBoxCollider(GameObject target, Bounds worldBounds)
        {
            var transform = target.transform;
            var local = new Bounds(transform.InverseTransformPoint(worldBounds.min), Vector3.zero);
            for (int i = 1; i < 8; i++)
            {
                var corner = new Vector3(
                    (i & 1) == 0 ? worldBounds.min.x : worldBounds.max.x,
                    (i & 2) == 0 ? worldBounds.min.y : worldBounds.max.y,
                    (i & 4) == 0 ? worldBounds.min.z : worldBounds.max.z);
                local.Encapsulate(transform.InverseTransformPoint(corner));
            }
            var collider = target.AddComponent<BoxCollider>();
            collider.center = local.center;
            collider.size = local.size;
        }

        static void CreatePreviewCamera()
        {
            var cameraObject = new GameObject(PreviewCameraName);
            cameraObject.tag = "MainCamera";
            var camera = cameraObject.AddComponent<Camera>();
            camera.fieldOfView = 55f;
            cameraObject.transform.position = new Vector3(3.6f, 2.8f, 3.6f);
            cameraObject.transform.LookAt(new Vector3(0f, 0.3f, 0f));
        }

        static void CreateDirectionalLight()
        {
            var lightObject = new GameObject("Directional Light");
            var light = lightObject.AddComponent<Light>();
            light.type = LightType.Directional;
            light.intensity = 1.0f;
            lightObject.transform.rotation = Quaternion.Euler(50f, -30f, 0f);
        }

        static string Format(double value) => value.ToString("F4", CultureInfo.InvariantCulture);

        static string Format(int value) => value.ToString(CultureInfo.InvariantCulture);

        // バイト単位で再現できるよう、改行は "\n" に固定し、BOM なしの UTF-8 で書く。
        // 小物のみ（props）の書式は変えない。pool、wall、halfExtents は家具を含むプールだけに書く。
        static void WriteLayout(
            string path,
            int seed,
            string pool,
            AssetDefinition[] assets,
            List<AssetLayout> layouts)
        {
            var json = new StringBuilder();
            json.Append("{\n");
            json.Append("  \"seed\": ").Append(Format(seed)).Append(",\n");
            json.Append("  \"config\": {\n");
            if (pool != PropsPool)
                json.Append("    \"pool\": \"").Append(pool).Append("\",\n");
            json.Append("    \"areaHalfExtent\": ").Append(Format(AreaHalfExtent)).Append(",\n");
            json.Append("    \"wallLimit\": ").Append(Format(WallLimit)).Append(",\n");
            json.Append("    \"minGap\": ").Append(Format(MinGap)).Append(",\n");
            json.Append("    \"maxAttempts\": ").Append(Format(MaxAttempts)).Append(",\n");
            json.Append("    \"keepOutRadius\": ").Append(Format(KeepOutRadius)).Append(",\n");
            json.Append("    \"counts\": [\n");
            for (int i = 0; i < assets.Length; i++)
            {
                var asset = assets[i];
                json.Append("      { \"id\": \"").Append(asset.id)
                    .Append("\", \"min\": ").Append(Format(asset.minCount))
                    .Append(", \"max\": ").Append(Format(asset.maxCount))
                    .Append(i < assets.Length - 1 ? " },\n" : " }\n");
            }
            json.Append("    ]\n");
            json.Append("  },\n");
            json.Append("  \"assets\": [\n");
            for (int i = 0; i < layouts.Count; i++)
            {
                var layout = layouts[i];
                json.Append("    {\n");
                json.Append("      \"id\": \"").Append(layout.id).Append("\",\n");
                json.Append("      \"requested\": ").Append(Format(layout.requested)).Append(",\n");
                json.Append("      \"footprintRadius\": ").Append(Format(layout.footprintRadius)).Append(",\n");
                if (layout.placed.Count == 0)
                {
                    json.Append("      \"placed\": [],\n");
                }
                else
                {
                    json.Append("      \"placed\": [\n");
                    for (int j = 0; j < layout.placed.Count; j++)
                    {
                        var placement = layout.placed[j];
                        json.Append("        { \"position\": [").Append(Format(placement.x))
                            .Append(", ").Append(Format(0.0))
                            .Append(", ").Append(Format(placement.z))
                            .Append("], \"yawDeg\": ").Append(Format(placement.yawDeg));
                        if (placement.wall != null)
                        {
                            json.Append(", \"wall\": \"").Append(placement.wall)
                                .Append("\", \"halfExtents\": [").Append(Format(placement.halfX))
                                .Append(", ").Append(Format(placement.halfZ))
                                .Append(']');
                        }
                        json.Append(j < layout.placed.Count - 1 ? " },\n" : " }\n");
                    }
                    json.Append("      ],\n");
                }
                json.Append("      \"unplaced\": ").Append(Format(layout.unplaced)).Append('\n');
                json.Append(i < layouts.Count - 1 ? "    },\n" : "    }\n");
            }
            json.Append("  ]\n");
            json.Append("}\n");

            // 差し替え先のフォルダが無くても書き出せるようにする。
            string fullPath = Path.GetFullPath(path);
            Directory.CreateDirectory(Path.GetDirectoryName(fullPath));
            File.WriteAllText(fullPath, json.ToString(), new UTF8Encoding(false));

            if (fullPath.StartsWith(Path.GetFullPath(Application.dataPath) + Path.DirectorySeparatorChar,
                    System.StringComparison.Ordinal))
                AssetDatabase.Refresh();
        }
    }
}
