using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using WheelDuck.W3Geo;

namespace WheelDuck.W3Geo.Editor
{
    // W3 幾何実測ベンチの構成と batchmode 実行。
    //   Unity -batchmode -projectPath .../unity -executeMethod WheelDuck.W3Geo.Editor.W3GeoSceneBuilder.BuildAndRun
    public static class W3GeoSceneBuilder
    {
        const string ScenePath = "Assets/Scenes/WheelDuck/W3Geo/W3GeoBench.unity";
        const string ArmPrefabPath = "Assets/Robots/SO101/Prefabs/so101_new_calib.prefab";
        const float StandTopY = 0.0536f;
        const string DoneFile = "/tmp/wheelduck_w3geo_done.txt";

        [MenuItem("WheelDuck/W3 Geo Build And Run")]
        public static void BuildAndRun()
        {
            BuildScene();
            RunPlayMode();
        }

        static void BuildScene()
        {
            Directory.CreateDirectory(Path.GetDirectoryName(
                Path.Combine(Application.dataPath, ScenePath.Substring("Assets/".Length)))!);
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            var floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
            floor.name = "Floor";
            floor.transform.position = new Vector3(0f, -0.005f, 0f);
            floor.transform.localScale = new Vector3(1.2f, 0.01f, 1.2f);

            var stand = GameObject.CreatePrimitive(PrimitiveType.Cube);
            stand.name = "ArmStand";
            stand.transform.position = new Vector3(0f, StandTopY / 2f, -0.048f);
            stand.transform.localScale = new Vector3(0.12f, StandTopY, 0.10f);

            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(ArmPrefabPath);
            var arm = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
            arm.name = "SO101Arm";
            arm.transform.position = new Vector3(0f, StandTopY, -0.048f);
            arm.transform.rotation = Quaternion.Euler(0f, -90f, 0f);

            var lightGo = new GameObject("KeyLight");
            var light = lightGo.AddComponent<Light>();
            light.type = LightType.Directional;
            light.intensity = 1.1f;
            lightGo.transform.rotation = Quaternion.Euler(50f, -30f, 0f);

            var camGo = new GameObject("MainCamera");
            camGo.tag = "MainCamera";
            var cam = camGo.AddComponent<Camera>();
            camGo.transform.position = new Vector3(0.35f, 0.35f, 0.35f);
            camGo.transform.LookAt(new Vector3(0f, 0.1f, 0f));
            cam.farClipPlane = 20f;

            var runnerGo = new GameObject("W3GeoRunner");
            runnerGo.AddComponent<W3GeoRunner>();

            EditorSceneManager.SaveScene(scene, ScenePath);
            Debug.Log("[W3GeoBuilder] scene saved: " + ScenePath);
        }

        static void RunPlayMode()
        {
            if (File.Exists(DoneFile)) File.Delete(DoneFile);
            var outDir = System.Environment.GetEnvironmentVariable("W3_OUT");
            if (!string.IsNullOrEmpty(outDir))
            {
                var done = Path.Combine(outDir, "geo_done.txt");
                if (File.Exists(done)) File.Delete(done);
            }
            EditorSceneManager.OpenScene(ScenePath);
            double start = EditorApplication.timeSinceStartup;
            EditorApplication.update += Watch;
            EditorApplication.isPlaying = true;

            void Watch()
            {
                var donePath = !string.IsNullOrEmpty(outDir)
                    ? Path.Combine(outDir, "geo_done.txt")
                    : Path.Combine(System.Environment.GetEnvironmentVariable("S2R_OUT_DIR") ?? Path.Combine(Path.GetTempPath(), "s2r"), "wheelduck-w3-geo", "geo_done.txt");
                if (File.Exists(donePath))
                {
                    EditorApplication.update -= Watch;
                    EditorApplication.isPlaying = false;
                    EditorApplication.delayCall += () => EditorApplication.Exit(0);
                }
                else if (EditorApplication.timeSinceStartup - start > 600)
                {
                    EditorApplication.update -= Watch;
                    Debug.LogError("[W3GeoBuilder] timeout");
                    EditorApplication.Exit(3);
                }
            }
        }
    }
}
