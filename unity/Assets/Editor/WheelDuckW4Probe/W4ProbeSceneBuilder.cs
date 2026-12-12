// W4 プローブのシーン構築と batchmode 実行（Editor 専用）。
// 新規シーン WheelDuck_W4Probe.unity を組み立て、ROS 系部品を無効化した SO-101 を台座へ載せ、
// W4ProbeRunner を付けて Play へ入る。ランナーが done ファイルを書いたら Play を止めて終了する。
using System;
using System.IO;
using Robots.SO101;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using WheelDuck.W4Probe;

namespace WheelDuckW4ProbeEditor
{
    public static class W4ProbeSceneBuilder
    {
        const string ScenePath = "Assets/Scenes/WheelDuck/WheelDuck_W4Probe.unity";
        const string ArmPrefabPath = "Assets/Robots/SO101/Prefabs/so101_new_calib.prefab";
        const string MatDir = "Assets/Scenes/WheelDuck/W4Probe/Materials";
        static readonly string DonePath = Path.Combine(System.Environment.GetEnvironmentVariable("S2R_OUT_DIR") ?? Path.Combine(Path.GetTempPath(), "s2r"), "wheelduck-w4-probe.done");
        const double TimeoutSec = 1800;

        static double s_startTime;
        static bool s_doneSeen;

        [MenuItem("WheelDuck/Build W4 Probe And Run")]
        public static void BuildAndRun()
        {
            if (File.Exists(DonePath)) File.Delete(DonePath);

            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // 環境光と主光源
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
            RenderSettings.ambientLight = new Color(0.5f, 0.5f, 0.5f);
            var lightGo = new GameObject("DirectionalLight");
            var light = lightGo.AddComponent<Light>();
            light.type = LightType.Directional;
            light.intensity = 1.6f;
            lightGo.transform.rotation = Quaternion.Euler(50f, -35f, 0f);

            // カメラ
            var camGo = new GameObject("MainCamera");
            camGo.tag = "MainCamera";
            var cam = camGo.AddComponent<Camera>();
            camGo.AddComponent<AudioListener>();
            cam.transform.position = new Vector3(-0.55f, 0.32f, -0.55f);
            cam.transform.LookAt(new Vector3(-0.14f, 0.02f, -0.06f));
            cam.nearClipPlane = 0.01f;
            cam.farClipPlane = 50f;

            // 床と台座（統合シーンのデッキ上面 0.0536 m を再現）
            var floorMat = MakeMaterial("FloorMat", new Color(0.45f, 0.45f, 0.48f));
            var floor = AddBox("Floor", new Vector3(0f, -0.05f, 0f), new Vector3(10f, 0.1f, 10f), floorMat);
            var standMat = MakeMaterial("StandMat", new Color(0.25f, 0.25f, 0.28f));
            AddBox("Stand", new Vector3(0f, 0.0268f, 0f), new Vector3(0.15f, 0.0536f, 0.20f), standMat);

            // アーム（統合シーンと同じ搭載: デッキ後部 z=-0.048、到達域が -x へ向くよう -90 度回転）
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(ArmPrefabPath);
            if (prefab == null) { Debug.LogError("[W4ProbeEditor] arm prefab not found: " + ArmPrefabPath); EditorApplication.Exit(2); return; }
            var arm = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
            arm.name = "SO101_OnDeck";
            arm.transform.position = new Vector3(0f, 0.0536f, -0.048f);
            arm.transform.rotation = Quaternion.Euler(0f, -90f, 0f);
            // ROS 系部品は無効化する（本プローブは Unity 側の直接駆動。指令の競合と接続リトライのログを避ける）
            var sub = arm.GetComponentInChildren<SO101JointCommandSubscriber>(true);
            if (sub != null) sub.enabled = false;
            var pub = arm.GetComponentInChildren<SO101JointStatePublisher>(true);
            if (pub != null) pub.enabled = false;

            // 対象物マテリアル（コンポーザーと同じ色づけ）
            var mats = new Material[]
            {
                MakeMaterial("ObjCube30", new Color(0.85f, 0.25f, 0.2f)),
                MakeMaterial("ObjCube40", new Color(0.2f, 0.6f, 0.85f)),
                MakeMaterial("ObjCube50", new Color(0.3f, 0.75f, 0.35f)),
                MakeMaterial("ObjCylinder", new Color(0.9f, 0.8f, 0.2f)),
                MakeMaterial("ObjSphere", new Color(0.7f, 0.4f, 0.85f)),
            };

            // ランナー
            var runnerGo = new GameObject("W4ProbeRunner");
            var runner = runnerGo.AddComponent<W4ProbeRunner>();
            runner.armRoot = arm.transform;
            runner.objectMaterials = mats;

            if (!AssetDatabase.IsValidFolder("Assets/Scenes/WheelDuck"))
                AssetDatabase.CreateFolder("Assets/Scenes", "WheelDuck");
            EditorSceneManager.SaveScene(scene, ScenePath);
            Debug.Log("[W4ProbeEditor] scene saved: " + ScenePath);

            s_startTime = EditorApplication.timeSinceStartup;
            s_doneSeen = false;
            EditorApplication.update += Watchdog;
            EditorApplication.isPlaying = true;
            Debug.Log("[W4ProbeEditor] entering play mode");
        }

        static void Watchdog()
        {
            if (!s_doneSeen)
            {
                if (File.Exists(DonePath))
                {
                    s_doneSeen = true;
                    EditorApplication.isPlaying = false;
                }
                else if (EditorApplication.timeSinceStartup - s_startTime > TimeoutSec)
                {
                    Debug.LogError("[W4ProbeEditor] timeout");
                    EditorApplication.update -= Watchdog;
                    EditorApplication.Exit(3);
                }
                return;
            }
            if (!EditorApplication.isPlaying)
            {
                EditorApplication.update -= Watchdog;
                Debug.Log("[W4ProbeEditor] done, exiting");
                EditorApplication.Exit(0);
            }
        }

        static GameObject AddBox(string name, Vector3 pos, Vector3 size, Material mat)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            go.transform.position = pos;
            go.transform.localScale = size;
            if (mat != null) go.GetComponent<Renderer>().sharedMaterial = mat;
            return go;
        }

        static Material MakeMaterial(string name, Color color)
        {
            if (!AssetDatabase.IsValidFolder(MatDir))
            {
                AssetDatabase.CreateFolder("Assets/Scenes/WheelDuck", "W4Probe");
                AssetDatabase.CreateFolder("Assets/Scenes/WheelDuck/W4Probe", "Materials");
            }
            string path = MatDir + "/" + name + ".mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Standard")) { color = color };
                AssetDatabase.CreateAsset(mat, path);
            }
            else
            {
                mat.color = color;
            }
            return mat;
        }
    }
}
