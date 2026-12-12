// Poly Haven（CC0）の HDRI と小物を使った試行シーンをコードから生成する Editor 補助。
// アセット実ファイルは Assets/ExternalAssets/PolyHaven/ に置かれている前提で、
// 部屋は DiffDriveRoomBuilder の既定寸法を使う。
// 何度実行しても新規シーンから作り直し、マテリアルは同じアセットを更新する。
using System.Collections.Generic;
using System.IO;
using Robots.DiffDrive.Room;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace Robots.Environments.Editor
{
    public static class EnvTrialSceneSetup
    {
        const string AssetRoot = "Assets/ExternalAssets/PolyHaven";
        const string HdriPath = AssetRoot + "/empty_warehouse_01/empty_warehouse_01_2k.hdr";
        const string EnvironmentsFolder = "Assets/Environments";
        const string ScenesFolder = EnvironmentsFolder + "/Scenes";
        const string MaterialsFolder = EnvironmentsFolder + "/Materials";
        const string ScenePath = ScenesFolder + "/EnvTrial.unity";
        const string SkyboxMaterialPath = ScenesFolder + "/EnvTrialSkybox.mat";
        const string PreviewCameraName = "PreviewCamera";
        const string PreviewPathVariable = "ENV_TRIAL_PREVIEW_PATH";
        const string DefaultPreviewPath = "/tmp/env_trial_preview.jpg";
        const int PreviewWidth = 1280;
        const int PreviewHeight = 720;

        const string CardboardBoxId = "cardboard_box_01";
        const string ToolboxId = "metal_toolbox";
        const string JerrycanId = "metal_jerrycan";
        const string BarrelId = "barrel_03";

        // 小物ごとの Standard シェーダの質感。
        static readonly (string id, float metallic, float glossiness)[] PropMaterials =
        {
            (CardboardBoxId, 0.0f, 0.25f),
            (BarrelId, 0.55f, 0.45f),
            (JerrycanId, 0.65f, 0.5f),
            (ToolboxId, 0.65f, 0.5f),
        };

        static string ModelPath(string id) => $"{AssetRoot}/{id}/{id}_1k.fbx";
        static string DiffusePath(string id) => $"{AssetRoot}/{id}/{id}_diff_1k.jpg";
        static string NormalPath(string id) => $"{AssetRoot}/{id}/{id}_nor_gl_1k.jpg";

        [MenuItem("Robots/Environments/Build trial scene")]
        public static void BuildTrialScene()
        {
            var missing = FindMissingAssets();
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

            DiffDriveRoomBuilder.Build(DiffDriveRoomDimensions.BuilderDefaults);
            SetUpSkybox();
            var materials = CreatePropMaterials();
            PlaceProps(materials);
            CreatePreviewCamera();
            CreateDirectionalLight();

            AssetDatabase.SaveAssets();
            if (!EditorSceneManager.SaveScene(scene, ScenePath))
            {
                Fail("シーンを保存できません: " + ScenePath);
                return;
            }
            Debug.Log("[Environments] trial scene saved: " + ScenePath);
        }

        /// <summary>
        /// 保存済みの試行シーンを PreviewCamera から撮影して JPEG に書き出す。
        /// 描画するため、batchmode では -nographics を付けずに実行する。
        /// </summary>
        public static void CapturePreview()
        {
            if (!File.Exists(ScenePath))
            {
                Fail("試行シーンがありません。先に BuildTrialScene を実行してください: " + ScenePath);
                return;
            }
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);

            var cameraObject = GameObject.Find(PreviewCameraName);
            var camera = cameraObject != null ? cameraObject.GetComponent<Camera>() : null;
            if (camera == null)
            {
                Fail(PreviewCameraName + " の Camera が見つかりません");
                return;
            }

            string outputPath = System.Environment.GetEnvironmentVariable(PreviewPathVariable);
            if (string.IsNullOrEmpty(outputPath)) outputPath = DefaultPreviewPath;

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

        static List<string> FindMissingAssets()
        {
            var missing = new List<string>();
            if (AssetDatabase.LoadAssetAtPath<Texture2D>(HdriPath) == null) missing.Add(HdriPath);
            foreach (var (id, _, _) in PropMaterials)
            {
                if (AssetDatabase.LoadAssetAtPath<GameObject>(ModelPath(id)) == null) missing.Add(ModelPath(id));
                if (AssetDatabase.LoadAssetAtPath<Texture2D>(DiffusePath(id)) == null) missing.Add(DiffusePath(id));
                if (AssetDatabase.LoadAssetAtPath<Texture2D>(NormalPath(id)) == null) missing.Add(NormalPath(id));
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

        static Dictionary<string, Material> CreatePropMaterials()
        {
            var materials = new Dictionary<string, Material>();
            foreach (var (id, metallic, glossiness) in PropMaterials)
            {
                EnsureNormalMapImport(NormalPath(id));

                var material = LoadOrCreateMaterial($"{MaterialsFolder}/{id}.mat", "Standard");
                material.mainTexture = AssetDatabase.LoadAssetAtPath<Texture2D>(DiffusePath(id));
                material.SetTexture("_BumpMap", AssetDatabase.LoadAssetAtPath<Texture2D>(NormalPath(id)));
                material.EnableKeyword("_NORMALMAP");
                material.SetFloat("_Metallic", metallic);
                material.SetFloat("_Glossiness", glossiness);
                EditorUtility.SetDirty(material);
                materials.Add(id, material);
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

        static void PlaceProps(Dictionary<string, Material> materials)
        {
            var props = new GameObject("Props").transform;

            var lowerBox = PlaceProp(props, CardboardBoxId, materials, new Vector3(-1.15f, 0f, 0.85f), 20f);
            float lowerBoxHeight = CombinedBounds(lowerBox).size.y;
            PlaceProp(props, CardboardBoxId, materials, new Vector3(-1.15f, lowerBoxHeight, 0.85f), 65f);

            PlaceProp(props, BarrelId, materials, new Vector3(1.25f, 0f, 0.65f), 0f);
            PlaceProp(props, JerrycanId, materials, new Vector3(0.85f, 0f, -1.15f), -35f);
            PlaceProp(props, ToolboxId, materials, new Vector3(-0.85f, 0f, -1.05f), 55f);
        }

        /// <summary>
        /// FBX を1つ配置する。position の x,z は原点の位置、y は底面（bounds.min.y）の高さ。
        /// </summary>
        static GameObject PlaceProp(
            Transform parent,
            string id,
            Dictionary<string, Material> materials,
            Vector3 position,
            float yaw)
        {
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(ModelPath(id));
            var instance = (GameObject)PrefabUtility.InstantiatePrefab(model);
            var transform = instance.transform;
            transform.SetParent(parent, false);
            transform.position = position;

            foreach (var renderer in instance.GetComponentsInChildren<MeshRenderer>())
            {
                var slots = new Material[renderer.sharedMaterials.Length];
                for (int i = 0; i < slots.Length; i++) slots[i] = materials[id];
                renderer.sharedMaterials = slots;
                PrefabUtility.RecordPrefabInstancePropertyModifications(renderer);
            }

            // 実寸と Collider は、Y回転で AABB が膨らむ前に求める。
            var bounds = CombinedBounds(instance);
            Debug.Log($"[Environments] {id} size [m]: x={bounds.size.x:F3} y={bounds.size.y:F3} z={bounds.size.z:F3}");
            if (instance.GetComponentInChildren<Collider>() == null)
                AddBoxCollider(instance, bounds);

            // FBX の取り込みで付く回転は保ったまま、ワールドの Y 軸まわりに回す。
            transform.rotation = Quaternion.Euler(0f, yaw, 0f) * transform.rotation;
            transform.position += Vector3.up * (position.y - CombinedBounds(instance).min.y);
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
    }
}
