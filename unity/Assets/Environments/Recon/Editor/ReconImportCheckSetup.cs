// PLY の取り込み確認シーンと検証用 Mac プレイヤーをコードから生成する Editor 補助。
// PLY はリポジトリに入れず、環境変数 RECON_PLY_PATH の絶対パスを実行時に読み込む。
// 何度実行しても新規シーンから作り直す。
using System.IO;
using GaussianSplatting.Runtime;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.Environments.Recon.Editor
{
    public static class ReconImportCheckSetup
    {
        const string ScenePath = "Assets/Environments/Recon/Scenes/ReconImportCheck.unity";
        const string PlyPathVariable = "RECON_PLY_PATH";
        const string BuildPathVariable = "RECON_BUILD_PATH";

        [MenuItem("Robots/Environments/Recon/Setup import check scene")]
        public static void SetupScene()
        {
            string plyPath = System.Environment.GetEnvironmentVariable(PlyPathVariable);
            if (string.IsNullOrEmpty(plyPath))
            {
                Fail(PlyPathVariable + " に PLY の絶対パスを指定してください");
                return;
            }

            // 手動実行では、開いているシーンの未保存の変更を黙って捨てない。
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
                return;

            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            var splatObject = new GameObject("GaussianSplat");
            var splatRenderer = splatObject.AddComponent<GaussianSplatRenderer>();
            splatRenderer.m_SourcePath = plyPath;

            var cameraObject = new GameObject("Main Camera");
            cameraObject.tag = "MainCamera";
            cameraObject.AddComponent<Camera>();
            var capture = cameraObject.AddComponent<ReconOrbitCapture>();
            capture.splatRenderer = splatRenderer;

            Directory.CreateDirectory(Path.GetDirectoryName(ScenePath));
            AssetDatabase.Refresh();
            if (!EditorSceneManager.SaveScene(scene, ScenePath))
            {
                Fail("シーンを保存できません: " + ScenePath);
                return;
            }
            Debug.Log("[Recon] import check scene saved: " + ScenePath);
        }

        [MenuItem("Robots/Environments/Recon/Build Mac player")]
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

        static void Fail(string message)
        {
            Debug.LogError("[Recon] " + message);
            if (Application.isBatchMode) EditorApplication.Exit(1);
        }
    }
}
