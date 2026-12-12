// F1 用のプロジェクト設定・シーン生成・プレーヤービルドを batchmode から呼ぶためのエディタスクリプト。
// tools/mac/20_unity_project.sh と 50_player.sh が -executeMethod で呼ぶ。メニュー Robots/F1/... からも実行できる。
//   Robots.F1.Editor.F1ProjectSetup.Configure      : ROS2 の Scripting Define、Active Input Handling=Both、runInBackground
//   Robots.F1.Editor.F1ProjectSetup.BuildScenes    : Assets/Scenes/F1/F1Test_Humble.unity（10000）と F1Test_Jazzy.unity（10001）
//   Robots.F1.Editor.F1ProjectSetup.BuildMacPlayer : unity/Builds/F1Player.app（GUI なしの試験用。手順 2-8）
// 注意（未検証）: Unity 6 での API 名は Unity 6000.0 のスクリプトリファレンスに基づく。実機での動作は F1 当日に確認する。
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.F1.Editor
{
    public static class F1ProjectSetup
    {
        const string SceneDir = "Assets/Scenes/F1";

        [MenuItem("Robots/F1/1. Configure project (ROS2 define, Input=Both)")]
        public static void Configure()
        {
            // ROS2 の define（ROS Settings の Protocol=ROS2 と同じ効果。ROSSettingsEditor は Obsolete な ForGroup 版を使うので、ここでは NamedBuildTarget 版）
            var target = NamedBuildTarget.Standalone;
            var defines = PlayerSettings.GetScriptingDefineSymbols(target).Split(';').Where(s => s.Length > 0).ToList();
            if (!defines.Contains("ROS2"))
            {
                defines.Add("ROS2");
                PlayerSettings.SetScriptingDefineSymbols(target, string.Join(";", defines));
            }

            // Active Input Handling = Both（ProjectSettings.asset の activeInputHandler: 2。FR-F1-8）
            var ps = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/ProjectSettings.asset").FirstOrDefault();
            if (ps != null)
            {
                var so = new SerializedObject(ps);
                var prop = so.FindProperty("activeInputHandler");
                if (prop != null)
                {
                    prop.intValue = 2;
                    so.ApplyModifiedPropertiesWithoutUndo();
                }
                else Debug.LogWarning("[F1] activeInputHandler プロパティが見つかりません。Player Settings で手動設定してください");
            }

            PlayerSettings.runInBackground = true; // NFR-F1-5

            // Fixed Timestep = 0.005（FR-F3-1 / NFR-F3-1 の既定値）
            // Time.fixedDeltaTime への代入は batchmode では TimeManager.asset に保存されない（Mac の 6000.0.85f1 で確認）。
            // そのため TimeManager.asset の Fixed Timestep（m_Count / m_Rate の有理数）を直接書く。
            // 20_unity_project.sh が TimeManager.asset の値を確かめ、0.005 でなければ FAIL にする。
            SetFixedTimestep(0.005);
            AssetDatabase.SaveAssets();
            Debug.Log($"[F1] setup configure done defines={PlayerSettings.GetScriptingDefineSymbols(target)} unity={Application.unityVersion} fixedDeltaTime={Time.fixedDeltaTime}");
        }

        static void SetFixedTimestep(double seconds)
        {
            var assets = AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TimeManager.asset");
            if (assets == null || assets.Length == 0) { Debug.LogError("[F1] setup TimeManager.asset を読めない"); return; }
            var so = new SerializedObject(assets[0]);
            var ft = so.FindProperty("Fixed Timestep");
            var count = ft?.FindPropertyRelative("m_Count");
            var num = ft?.FindPropertyRelative("m_Rate.m_Numerator");
            var den = ft?.FindPropertyRelative("m_Rate.m_Denominator");
            if (count == null || num == null || den == null) { Debug.LogError("[F1] setup Fixed Timestep の項目が見つからない"); return; }
            // 秒 = m_Count * m_Denominator / m_Numerator
            count.longValue = (long)System.Math.Round(seconds * num.longValue / den.longValue);
            so.ApplyModifiedPropertiesWithoutUndo();
            AssetDatabase.SaveAssets();
        }

        [MenuItem("Robots/F1/2. Build F1 test scenes")]
        public static void BuildScenes()
        {
            Directory.CreateDirectory(SceneDir);
            var paths = new List<string>
            {
                BuildScene("F1Test_Humble", F1Target.Humble),
                BuildScene("F1Test_Jazzy", F1Target.Jazzy),
            };
            EditorBuildSettings.scenes = paths.Select(p => new EditorBuildSettingsScene(p, true)).ToArray();
            AssetDatabase.SaveAssets();
            Debug.Log("[F1] setup scenes done " + string.Join(",", paths));
        }

        static string BuildScene(string name, F1Target target)
        {
            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);

            var rosGo = new GameObject("ROSConnection");
            var ros = rosGo.AddComponent<ROSConnection>();
            ros.RosIPAddress = "127.0.0.1";
            ros.RosPort = (int)target;
            ros.ConnectOnStart = true;
            ros.ShowHud = true;

            var f1 = new GameObject("F1Test");
            var cfg = f1.AddComponent<F1Config>();
            cfg.target = target;
            f1.AddComponent<UnityPingPublisher>();
            f1.AddComponent<CmdVelSubscriber>();
            f1.AddComponent<F1RttProbe>();
            f1.AddComponent<F1LoadTest>();

            string path = $"{SceneDir}/{name}.unity";
            EditorSceneManager.SaveScene(scene, path);
            return path;
        }

        [MenuItem("Robots/F1/3. Build macOS player (Builds/F1Player.app)")]
        public static void BuildMacPlayer()
        {
            if (EditorBuildSettings.scenes.Length == 0) BuildScenes();
            var opts = new BuildPlayerOptions
            {
                // 先頭のシーンだけ入れる。接続先はプレーヤーの引数 -rosPort / -f1Distro で切り替える
                scenes = new[] { EditorBuildSettings.scenes[0].path },
                locationPathName = "Builds/F1Player.app",
                target = BuildTarget.StandaloneOSX,
                options = BuildOptions.Development,
            };
            var report = BuildPipeline.BuildPlayer(opts);
            Debug.Log($"[F1] setup player_build result={report.summary.result} errors={report.summary.totalErrors} " +
                      $"size={report.summary.totalSize} path={opts.locationPathName}");
            if (Application.isBatchMode && report.summary.result != UnityEditor.Build.Reporting.BuildResult.Succeeded)
                EditorApplication.Exit(1);
        }
    }
}
