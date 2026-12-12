using System.IO;
using Robots.SO101;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using WheelDuck.W2W3;

namespace WheelDuck.W2W3.Editor
{
    // 統合シーンの W2/W3 試行用コピーを作り、batchmode で Play する。
    //   Unity -batchmode -projectPath .../unity -executeMethod WheelDuck.W2W3.Editor.WheelDuckW2W3Setup.BuildAndRun
    // 環境変数: WD_OUT（出力先）, WD_ROS_PORT（ROSConnection の接続先ポート、既定 10042）,
    //   WD_UNIT_PROFILE（任意。SO-101 の個体プロファイルのパス。評価試行での指定用）
    public static class WheelDuckW2W3Setup
    {
        const string SourceScenePath = "Assets/Scenes/WheelDuck/WheelDuck_Integrated.unity";
        const string RunScenePath = "Assets/Scenes/WheelDuck/WheelDuck_Integrated_W2W3.unity";

        [MenuItem("WheelDuck/W2W3 Build And Run")]
        public static void BuildAndRun()
        {
            var outDir = System.Environment.GetEnvironmentVariable("WD_OUT");
            if (string.IsNullOrEmpty(outDir)) outDir = "/tmp/wheelduck-w2w3";
            Directory.CreateDirectory(outDir);
            var donePath = Path.Combine(outDir, "run_done.txt");
            if (File.Exists(donePath)) File.Delete(donePath);
            var finishPath = Path.Combine(outDir, "finish.txt");
            if (File.Exists(finishPath)) File.Delete(finishPath);

            var scene = EditorSceneManager.OpenScene(SourceScenePath);

            // --- 記録用の実測（W1 円柱、搭載位置） ---
            var cyl = GameObject.Find("PickObject_CylinderD32H64");
            if (cyl != null)
            {
                var rend = cyl.GetComponent<Renderer>();
                Debug.Log($"[WDSetup] cylinder bounds size={rend.bounds.size} center={rend.bounds.center}");
            }
            else Debug.LogError("[WDSetup] cylinder not found");

            var arm = Object.FindFirstObjectByType<SO101Arm>();
            if (arm == null) { Debug.LogError("[WDSetup] SO101Arm not found"); EditorApplication.Exit(2); return; }
            var baseLink = FindByName(arm.transform, "base_link");
            Debug.Log($"[WDSetup] arm root pos={arm.transform.position} rotY={arm.transform.eulerAngles.y}");
            Debug.Log($"[WDSetup] base_link world pos={baseLink.position} forward={baseLink.forward}");

            // --- SO-101 側の stamp を PhysicsTime へ（/clock 一本化に合わせる） ---
            var publisher = arm.GetComponentInChildren<SO101JointStatePublisher>(true);
            if (publisher != null)
            {
                // Prefab インスタンスへの直接代入は override として保存されないため SerializedObject 経由にする。
                var so = new SerializedObject(publisher);
                var prop = so.FindProperty("stampSource");
                if (prop != null)
                {
                    prop.enumValueIndex = (int)SO101StampSource.PhysicsTime;
                    so.ApplyModifiedProperties();
                    Debug.Log("[WDSetup] stampSource=PhysicsTime (serialized)");
                }
                else Debug.LogError("[WDSetup] stampSource property not found");
            }
            else Debug.LogError("[WDSetup] SO101JointStatePublisher not found");

            // --- ROSConnection の接続先ポート（専用エンドポイントへ） ---
            int port = 10042;
            var portEnv = System.Environment.GetEnvironmentVariable("WD_ROS_PORT");
            if (!string.IsNullOrEmpty(portEnv)) int.TryParse(portEnv, out port);
            bool portSet = false;
            foreach (var mb in Object.FindObjectsByType<MonoBehaviour>(FindObjectsSortMode.None))
            {
                if (mb.GetType().FullName == "Unity.Robotics.ROSTCPConnector.ROSConnection")
                {
                    var so = new SerializedObject(mb);
                    var prop = so.FindProperty("m_RosPort");
                    if (prop != null) { prop.intValue = port; so.ApplyModifiedProperties(); portSet = true; }
                }
            }
            Debug.Log($"[WDSetup] ROSConnection port -> {port} (set={portSet})");

            // DiffDrivePlayerConfig が Awake で ROSConnection へ接続先を書き込む設計のため、
            // そちらの rosPort も合わせないと接続先が戻ってしまう（1回目の試行で確認）。
            bool cfgSet = false;
            foreach (var mb in Object.FindObjectsByType<MonoBehaviour>(FindObjectsSortMode.None))
            {
                if (mb.GetType().FullName == "Robots.DiffDrive.DiffDrivePlayerConfig")
                {
                    var so = new SerializedObject(mb);
                    var prop = so.FindProperty("rosPort");
                    if (prop != null) { prop.intValue = port; so.ApplyModifiedProperties(); cfgSet = true; }
                }
            }
            Debug.Log($"[WDSetup] DiffDrivePlayerConfig rosPort -> {port} (set={cfgSet})");

            // --- 個体プロファイルの指定（評価試行用） ---
            // 環境変数 WD_UNIT_PROFILE があれば、SO101ProfileLoader の
            // unitProfilePath へ SerializedObject 経由で設定する（Prefab
            // インスタンスへの override としてラン用シーンのコピーにだけ残り、
            // 正本のシーン・プレハブ・型式既定プロファイルは変更しない）。
            // 指定があるのにローダが見つからない場合は、条件違いのまま
            // 走らせないようエラーで止める。
            var unitProfile = System.Environment.GetEnvironmentVariable("WD_UNIT_PROFILE");
            if (!string.IsNullOrEmpty(unitProfile))
            {
                var loaders = Object.FindObjectsByType<SO101ProfileLoader>(
                    FindObjectsInactive.Include, FindObjectsSortMode.None);
                if (loaders.Length == 0)
                {
                    Debug.LogError("[WDSetup] WD_UNIT_PROFILE is set but SO101ProfileLoader not found");
                    EditorApplication.Exit(2);
                    return;
                }
                var loaderSo = new SerializedObject(loaders[0]);
                var loaderProp = loaderSo.FindProperty("unitProfilePath");
                if (loaderProp == null)
                {
                    Debug.LogError("[WDSetup] unitProfilePath property not found");
                    EditorApplication.Exit(2);
                    return;
                }
                loaderProp.stringValue = unitProfile;
                loaderSo.ApplyModifiedProperties();
                Debug.Log($"[WDSetup] unitProfilePath -> {unitProfile} (serialized)");
            }

            // --- 撮影カメラとランナー ---
            var camGo = new GameObject("W2W3Camera");
            var cam = camGo.AddComponent<Camera>();
            camGo.transform.position = new Vector3(-0.58f, 0.40f, 0.50f);
            camGo.transform.LookAt(new Vector3(-0.09f, 0.02f, 0.02f));
            cam.fieldOfView = 55f;
            cam.nearClipPlane = 0.01f;
            cam.farClipPlane = 30f;

            var runnerGo = new GameObject("WheelDuckIntegratedRunner");
            runnerGo.AddComponent<WheelDuckIntegratedRunner>();

            EditorSceneManager.SaveScene(scene, RunScenePath);
            Debug.Log("[WDSetup] run scene saved: " + RunScenePath);

            EditorSceneManager.OpenScene(RunScenePath);
            double start = EditorApplication.timeSinceStartup;
            EditorApplication.update += Watch;
            EditorApplication.isPlaying = true;

            void Watch()
            {
                if (File.Exists(donePath))
                {
                    EditorApplication.update -= Watch;
                    EditorApplication.isPlaying = false;
                    EditorApplication.Exit(0);
                }
                else if (EditorApplication.timeSinceStartup - start > 1500)
                {
                    EditorApplication.update -= Watch;
                    Debug.LogError("[WDSetup] timeout");
                    EditorApplication.Exit(3);
                }
            }
        }

        static Transform FindByName(Transform root, string name)
        {
            if (root.name == name) return root;
            foreach (Transform c in root)
            {
                var hit = FindByName(c, name);
                if (hit != null) return hit;
            }
            return null;
        }
    }
}
