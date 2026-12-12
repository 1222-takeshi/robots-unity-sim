// 占有グリッドから作った簡易衝突形状の確認シーン、検証用 Mac プレイヤーをコードから生成する Editor 補助。
// PLY はリポジトリに入れず、環境変数 RECON_PLY_PATH の絶対パスを実行時に読み込む。
// 上向きと地面平面は tools/sim2real/recon_up_axis.py の出力 JSON（RECON_ALIGN_JSON）、
// 箱は tools/sim2real/occupancy_to_boxes.py の出力 JSON（RECON_BOXES_JSON）から取る。
// 何度実行しても新規シーンから作り直す。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using GaussianSplatting.Runtime;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace Robots.Environments.Recon.Editor
{
    public static class ReconOccupancySetup
    {
        const string ScenePath = "Assets/Environments/Recon/Scenes/ReconOccupancy.unity";
        const string PlyPathVariable = "RECON_PLY_PATH";
        const string AlignJsonVariable = "RECON_ALIGN_JSON";
        const string BoxesJsonVariable = "RECON_BOXES_JSON";
        const string BuildPathVariable = "RECON_BUILD_PATH";
        const string ThicknessVariable = "RECON_GROUND_THICKNESS";
        const string ProbeRadiusVariable = "RECON_PROBE_RADIUS";
        const string ProbeDropVariable = "RECON_PROBE_DROP";
        const float DefaultThickness = 1.0f;
        const float ProbeDropRatio = 10f;
        const int TileVoxels = 32;
        // 箱の座標系と地面の座標系の軸が同じ推定から来ていることを確かめる許容差。
        const float AxisTolerance = 1e-4f;

        // recon_up_axis.py の出力のうち、シーン生成に使う項目。名前は JSON のキーと一致させる。
        [Serializable]
        class Alignment
        {
            public float[] up_axis;
            public float angle_to_declared_deg;
            public float[] ground_center;
            public float[] axis_u;
            public float[] axis_v;
            public float[] range_u;
            public float[] range_v;
        }

        // occupancy_to_boxes.py の出力のうち、シーン生成に使う項目。名前は JSON のキーと一致させる。
        [Serializable]
        class BoxesFile
        {
            public GridFrame grid;
            public Parameters parameters;
            public Box[] boxes;
            public ProbeTarget probe_target;
        }

        [Serializable]
        class GridFrame
        {
            public float[] origin;
            public Axes axes;
            public float voxel_size;
        }

        [Serializable]
        class Axes
        {
            public float[] axis_u;
            public float[] up_axis;
            public float[] axis_v;
        }

        [Serializable]
        class Parameters
        {
            public float probe_radius;
        }

        [Serializable]
        class Box
        {
            public float[] center;
            public float[] size;
        }

        [Serializable]
        class ProbeTarget
        {
            public int box_index;
            public float[] top_center;
        }

        [MenuItem("Robots/Environments/Recon/Setup occupancy scene")]
        public static void SetupScene()
        {
            string plyPath = System.Environment.GetEnvironmentVariable(PlyPathVariable);
            if (string.IsNullOrEmpty(plyPath))
            {
                Fail(PlyPathVariable + " に PLY の絶対パスを指定してください");
                return;
            }
            string alignPath = System.Environment.GetEnvironmentVariable(AlignJsonVariable);
            if (string.IsNullOrEmpty(alignPath))
            {
                Fail(AlignJsonVariable + " に recon_up_axis.py の出力 JSON を指定してください");
                return;
            }
            string boxesPath = System.Environment.GetEnvironmentVariable(BoxesJsonVariable);
            if (string.IsNullOrEmpty(boxesPath))
            {
                Fail(BoxesJsonVariable + " に occupancy_to_boxes.py の出力 JSON を指定してください");
                return;
            }

            if (!TryReadJson(alignPath, out Alignment alignment)) return;
            if (alignment == null || !HasLength(alignment.up_axis, 3) || !HasLength(alignment.ground_center, 3) ||
                !HasLength(alignment.axis_u, 3) || !HasLength(alignment.axis_v, 3) ||
                !HasLength(alignment.range_u, 2) || !HasLength(alignment.range_v, 2))
            {
                Fail("JSON の項目が足りません: " + alignPath);
                return;
            }

            float widthU = alignment.range_u[1] - alignment.range_u[0];
            float widthV = alignment.range_v[1] - alignment.range_v[0];
            if (widthU <= 0f || widthV <= 0f)
            {
                Fail("range_u / range_v の幅が正ではありません");
                return;
            }

            if (!TryReadJson(boxesPath, out BoxesFile data)) return;
            if (data == null || data.grid == null || !HasLength(data.grid.origin, 3) || data.grid.axes == null ||
                !HasLength(data.grid.axes.axis_u, 3) || !HasLength(data.grid.axes.up_axis, 3) ||
                !HasLength(data.grid.axes.axis_v, 3) || data.parameters == null || data.boxes == null)
            {
                Fail("JSON の項目が足りません: " + boxesPath);
                return;
            }
            if (!IsPositive(data.grid.voxel_size) || !IsPositive(data.parameters.probe_radius))
            {
                Fail("grid.voxel_size と parameters.probe_radius は正の値が必要です: " + boxesPath);
                return;
            }
            if (data.boxes.Length == 0)
            {
                Fail("箱が 0 件です: " + boxesPath);
                return;
            }
            for (int i = 0; i < data.boxes.Length; i++)
            {
                var box = data.boxes[i];
                if (box == null || !HasLength(box.center, 3) || !HasLength(box.size, 3) ||
                    !IsPositive(box.size[0]) || !IsPositive(box.size[1]) || !IsPositive(box.size[2]))
                {
                    Fail($"boxes[{i}] の center または size が不正です: {boxesPath}");
                    return;
                }
            }
            // probe_target が null の JSON は、項目が空の値として読まれる。
            var target = data.probe_target;
            if (target == null || !HasLength(target.top_center, 3))
            {
                Fail("probe_target がありません: " + boxesPath);
                return;
            }
            if (target.box_index < 0 || target.box_index >= data.boxes.Length)
            {
                Fail("probe_target.box_index が範囲外です: " + boxesPath);
                return;
            }

            Vector3 up = ToVector3(alignment.up_axis).normalized;
            Vector3 axisU = ToVector3(alignment.axis_u).normalized;
            Vector3 axisV = ToVector3(alignment.axis_v).normalized;
            if (Vector3.Distance(axisU, ToVector3(data.grid.axes.axis_u)) > AxisTolerance ||
                Vector3.Distance(up, ToVector3(data.grid.axes.up_axis)) > AxisTolerance ||
                Vector3.Distance(axisV, ToVector3(data.grid.axes.axis_v)) > AxisTolerance)
            {
                Fail($"{AlignJsonVariable} と {BoxesJsonVariable} の軸が一致しません。" +
                     "グリッドの生成に使った上向き推定 JSON を指定してください");
                return;
            }

            if (!TryReadFloat(ThicknessVariable, DefaultThickness, out float thickness)) return;
            if (!TryReadFloat(ProbeRadiusVariable, 0f, out float probeRadius)) return;
            if (probeRadius == 0f) probeRadius = data.parameters.probe_radius;
            if (!TryReadFloat(ProbeDropVariable, probeRadius * ProbeDropRatio, out float dropHeight)) return;
            if (thickness <= 0f || probeRadius <= 0f || dropHeight < 0f)
            {
                Fail($"{ThicknessVariable} と {ProbeRadiusVariable} は正、{ProbeDropVariable} は 0 以上にしてください");
                return;
            }

            // 手動実行では、開いているシーンの未保存の変更を黙って捨てない。
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
                return;

            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // 最小回転で上向きを +Y に合わせる（ヨーは定まらない）。
            var splatRotation = Quaternion.FromToRotation(up, Vector3.up);

            var splatObject = new GameObject("GaussianSplat");
            splatObject.transform.rotation = splatRotation;
            var splatRenderer = splatObject.AddComponent<GaussianSplatRenderer>();
            splatRenderer.m_SourcePath = plyPath;

            // 列が (axis_u, up_axis, axis_v) の基底。axis_v = cross(axis_u, up) なので回転で表せる。
            var basisRotation = Quaternion.LookRotation(axisV, up);
            float midU = (alignment.range_u[0] + alignment.range_u[1]) * 0.5f;
            float midV = (alignment.range_v[0] + alignment.range_v[1]) * 0.5f;
            Vector3 localTopCenter = ToVector3(alignment.ground_center) + axisU * midU + axisV * midV;

            var groundObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            groundObject.name = "GroundCollider";
            groundObject.transform.rotation = splatRotation * basisRotation;
            // 上面が地面平面に一致するように、厚みの半分だけ下げる。
            groundObject.transform.position = splatRotation * (localTopCenter - up * (thickness * 0.5f));
            groundObject.transform.localScale = new Vector3(widthU, thickness, widthV);

            // 半透明シェーダはシーンから参照されないとプレイヤーに含まれないため、
            // 代理メッシュのマテリアルはここで割り当ててシーンに保存する。
            var proxyShader = Shader.Find("Legacy Shaders/Transparent/Diffuse");
            if (proxyShader == null) proxyShader = Shader.Find("Transparent/Diffuse");
            if (proxyShader == null)
            {
                Fail("半透明シェーダが見つかりません");
                return;
            }
            groundObject.GetComponent<MeshRenderer>().sharedMaterial =
                new Material(proxyShader) { color = new Color(1f, 0.55f, 0.1f, 0.35f) };
            var boxMaterial = new Material(proxyShader) { color = new Color(0.2f, 0.75f, 1.0f, 0.35f) };

            Vector3 origin = ToVector3(data.grid.origin);
            int chunkCount = CreateColliders(data, origin, axisU, axisV, splatRotation, basisRotation, boxMaterial);

            // 対象の上面中心を PLY 座標に直してから、splat と同じ回転でワールドに移す。
            Vector3 targetLocal = origin + axisU * target.top_center[0] + up * target.top_center[1] +
                                  axisV * target.top_center[2];
            Vector3 targetTopCenter = splatRotation * targetLocal;

            var probeObject = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            probeObject.name = "ProbeSphere";
            probeObject.transform.localScale = Vector3.one * (2f * probeRadius);
            probeObject.transform.position = targetTopCenter + Vector3.up * (dropHeight + probeRadius);
            var probe = probeObject.AddComponent<Rigidbody>();
            probe.isKinematic = true; // 落下の開始は ReconOccupancyCheck が制御する

            var cameraObject = new GameObject("Main Camera");
            cameraObject.tag = "MainCamera";
            cameraObject.AddComponent<Camera>();
            var check = cameraObject.AddComponent<ReconOccupancyCheck>();
            check.splatRenderer = splatRenderer;
            check.probe = probe;
            check.probeRadius = probeRadius;
            check.targetTopCenter = targetTopCenter;
            check.targetTopY = targetTopCenter.y;
            check.expectedRestY = targetTopCenter.y + probeRadius;
            check.boxCount = data.boxes.Length;
            check.chunkCount = chunkCount;
            check.targetBoxIndex = target.box_index;
            check.upAxis = up;
            check.angleToDeclaredDeg = alignment.angle_to_declared_deg;

            // 代理メッシュとプローブをスクリーンショットで見やすくするための光源。
            // 周回撮影には影響させないため消灯しておき、プローブ確認の撮影時に ReconOccupancyCheck が点ける。
            var lightObject = new GameObject("VerificationLight");
            lightObject.transform.rotation = Quaternion.Euler(50f, -30f, 0f);
            var verificationLight = lightObject.AddComponent<Light>();
            verificationLight.type = LightType.Directional;
            verificationLight.intensity = 1.0f;
            verificationLight.enabled = false;
            check.verificationLight = verificationLight;

            Directory.CreateDirectory(Path.GetDirectoryName(ScenePath));
            AssetDatabase.Refresh();
            if (!EditorSceneManager.SaveScene(scene, ScenePath))
            {
                Fail("シーンを保存できません: " + ScenePath);
                return;
            }
            Debug.Log($"[Recon] occupancy scene saved: {ScenePath} boxes={data.boxes.Length} chunks={chunkCount} " +
                      $"targetBox={target.box_index} targetTopCenter={targetTopCenter.ToString("F4")} " +
                      $"probeRadius={probeRadius} drop={dropHeight}");
        }

        // 箱をタイルごとのチャンクに分けて置き、チャンク数を返す。分割は形状を変えない。
        static int CreateColliders(BoxesFile data, Vector3 origin, Vector3 axisU, Vector3 axisV,
            Quaternion splatRotation, Quaternion basisRotation, Material material)
        {
            float tile = TileVoxels * data.grid.voxel_size;
            var tiles = new SortedDictionary<(int u, int v), List<Box>>();
            foreach (var box in data.boxes)
            {
                var key = (Mathf.FloorToInt(box.center[0] / tile), Mathf.FloorToInt(box.center[2] / tile));
                if (!tiles.TryGetValue(key, out var list)) tiles.Add(key, list = new List<Box>());
                list.Add(box);
            }

            var root = new GameObject("OccupancyColliders");
            root.transform.rotation = splatRotation;
            foreach (var pair in tiles)
            {
                float u0 = pair.Key.u * tile;
                float v0 = pair.Key.v * tile;
                var chunk = new GameObject($"Chunk_{pair.Key.u}_{pair.Key.v}");
                chunk.transform.SetParent(root.transform, false);
                chunk.transform.localPosition = origin + axisU * u0 + axisV * v0;
                chunk.transform.localRotation = basisRotation;

                var offset = new Vector3(u0, 0f, v0);
                var vertices = new List<Vector3>();
                var normals = new List<Vector3>();
                var triangles = new List<int>();
                foreach (var box in pair.Value)
                {
                    var collider = chunk.AddComponent<BoxCollider>();
                    collider.center = ToVector3(box.center) - offset;
                    collider.size = ToVector3(box.size);
                    AddBox(collider.center, collider.size * 0.5f, vertices, normals, triangles);
                }

                var mesh = new Mesh { name = chunk.name, indexFormat = IndexFormat.UInt32 };
                mesh.SetVertices(vertices);
                mesh.SetNormals(normals);
                mesh.SetTriangles(triangles, 0);
                mesh.RecalculateBounds();
                chunk.AddComponent<MeshFilter>().sharedMesh = mesh;
                chunk.AddComponent<MeshRenderer>().sharedMaterial = material;
            }
            return tiles.Count;
        }

        // 直方体を 12 三角形で足す。面ごとに法線を分けるため、角の頂点は面の数だけ重複させる。
        static void AddBox(Vector3 center, Vector3 half,
            List<Vector3> vertices, List<Vector3> normals, List<int> triangles)
        {
            // (法線, 接線 a, 接線 b)。cross(a, b) が法線になる並びにして、外側を表にする。
            AddFace(center, half, Vector3.right, Vector3.up, Vector3.forward, vertices, normals, triangles);
            AddFace(center, half, Vector3.left, Vector3.forward, Vector3.up, vertices, normals, triangles);
            AddFace(center, half, Vector3.up, Vector3.forward, Vector3.right, vertices, normals, triangles);
            AddFace(center, half, Vector3.down, Vector3.right, Vector3.forward, vertices, normals, triangles);
            AddFace(center, half, Vector3.forward, Vector3.right, Vector3.up, vertices, normals, triangles);
            AddFace(center, half, Vector3.back, Vector3.up, Vector3.right, vertices, normals, triangles);
        }

        static void AddFace(Vector3 center, Vector3 half, Vector3 normal, Vector3 a, Vector3 b,
            List<Vector3> vertices, List<Vector3> normals, List<int> triangles)
        {
            int first = vertices.Count;
            Vector3 middle = center + Vector3.Scale(normal, half);
            Vector3 da = Vector3.Scale(a, half);
            Vector3 db = Vector3.Scale(b, half);
            vertices.Add(middle - da - db);
            vertices.Add(middle + da - db);
            vertices.Add(middle + da + db);
            vertices.Add(middle - da + db);
            for (int i = 0; i < 4; i++) normals.Add(normal);
            triangles.AddRange(new[] { first, first + 1, first + 2, first, first + 2, first + 3 });
        }

        [MenuItem("Robots/Environments/Recon/Build occupancy Mac player")]
        public static void BuildMacPlayer()
        {
            string buildPath = System.Environment.GetEnvironmentVariable(BuildPathVariable);
            if (string.IsNullOrEmpty(buildPath))
            {
                Fail(BuildPathVariable + " に出力先を指定してください");
                return;
            }
            if (!File.Exists(ScenePath))
            {
                Fail("確認シーンがありません。先に SetupScene を実行してください: " + ScenePath);
                return;
            }

            var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = new[] { ScenePath },
                locationPathName = buildPath,
                target = BuildTarget.StandaloneOSX,
                options = BuildOptions.None,
            });

            var summary = report.summary;
            Debug.Log($"[Recon] build {summary.result}: path={summary.outputPath} size={summary.totalSize} " +
                      $"errors={summary.totalErrors} warnings={summary.totalWarnings} time={summary.totalTime}");
            if (summary.result != BuildResult.Succeeded) Fail("プレイヤーのビルドに失敗しました");
        }

        static bool TryReadJson<T>(string path, out T value) where T : class
        {
            value = null;
            try
            {
                value = JsonUtility.FromJson<T>(File.ReadAllText(path));
                return true;
            }
            catch (Exception e)
            {
                Fail("JSON を読めません: " + path + ": " + e.Message);
                return false;
            }
        }

        static bool HasLength(float[] values, int length)
        {
            if (values == null || values.Length != length) return false;
            foreach (float value in values)
                if (float.IsNaN(value) || float.IsInfinity(value)) return false;
            return true;
        }

        static bool IsPositive(float value) => value > 0f && !float.IsInfinity(value);

        static Vector3 ToVector3(float[] values) => new Vector3(values[0], values[1], values[2]);

        // 未指定なら fallback。数値として読めない指定は失敗にする。
        static bool TryReadFloat(string variable, float fallback, out float value)
        {
            string text = System.Environment.GetEnvironmentVariable(variable);
            value = fallback;
            if (string.IsNullOrEmpty(text)) return true;
            if (float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value) &&
                !float.IsNaN(value) && !float.IsInfinity(value))
                return true;
            Fail(variable + " を数値として読めません: " + text);
            return false;
        }

        static void Fail(string message)
        {
            Debug.LogError("[Recon] " + message);
            if (Application.isBatchMode) EditorApplication.Exit(1);
        }
    }
}
