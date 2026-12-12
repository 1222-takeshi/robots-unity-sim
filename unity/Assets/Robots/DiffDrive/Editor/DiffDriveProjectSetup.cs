// DiffDrive 用のシーン生成・プレーヤービルドを batchmode から呼ぶためのエディタスクリプト。
//   Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildScene     : Assets/Robots/DiffDrive/Scenes/DiffDrive.unity を生成する
//   Robots.DiffDrive.Editor.DiffDriveProjectSetup.BuildMacPlayer : unity/Builds/DDPlayer.app を作る
// シーン生成時のシナリオ（素の部屋／障害物／家地形／動的障害物）は環境変数 DD_SCENARIO
// （plain / obstacles / house / dynamic / dynamic_probe / dynamic_crossing_probe / dynamic_clear、未指定は plain = 素の部屋）で選ぶ。定義は
// DiffDriveScenario（正本は diff-drive-robot の tools/sim_eval/scenarios/）。
// EditorBuildSettings は書き換えない（対象シーンは BuildPlayerOptions で直接指定する）。
// productName はビルド中だけ DDPlayer に変え、終わったら元へ戻す（ProjectSettings.asset に差分を残さない）。
using System;
using System.IO;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Robots.DiffDrive.Room;
using Robots.DiffDrive.Vehicle;
using Robots.SimCommon;

namespace Robots.DiffDrive.Editor
{
    public static class DiffDriveProjectSetup
    {
        public const string ScenePath = "Assets/Robots/DiffDrive/Scenes/DiffDrive.unity";
        const string SceneDirFullPath = "Robots/DiffDrive/Scenes";
        const string PlayerPath = "Builds/DDPlayer.app";
        const string PlayerProductName = "DDPlayer";
        /// <summary>シナリオを選ぶ環境変数（plain / obstacles / house / dynamic / dynamic_probe / dynamic_crossing_probe / dynamic_clear）。</summary>
        public const string ScenarioEnvVar = "DD_SCENARIO";

        [MenuItem("Robots/DiffDrive/Player/1. Build DiffDrive scene")]
        public static void BuildScene()
        {
            BuildSceneInternal(ResolveScenarioFromEnvironment());
        }

        [MenuItem("Robots/DiffDrive/Player/1b. Build DiffDrive scene (obstacles)")]
        public static void BuildSceneObstacles()
        {
            BuildSceneInternal(DiffDriveScenarioKind.Obstacles);
        }

        [MenuItem("Robots/DiffDrive/Player/1c. Build DiffDrive scene (house)")]
        public static void BuildSceneHouse()
        {
            BuildSceneInternal(DiffDriveScenarioKind.House);
        }

        [MenuItem("Robots/DiffDrive/Player/1d. Build DiffDrive scene (dynamic)")]
        public static void BuildSceneDynamic()
        {
            BuildSceneInternal(DiffDriveScenarioKind.Dynamic);
        }

        [MenuItem("Robots/DiffDrive/Player/1e. Build DiffDrive scene (dynamic_probe)")]
        public static void BuildSceneDynamicProbe()
        {
            BuildSceneInternal(DiffDriveScenarioKind.DynamicProbe);
        }

        [MenuItem("Robots/DiffDrive/Player/1f. Build DiffDrive scene (dynamic_crossing_probe)")]
        public static void BuildSceneDynamicCrossingProbe()
        {
            BuildSceneInternal(DiffDriveScenarioKind.DynamicCrossingProbe);
        }

        [MenuItem("Robots/DiffDrive/Player/1g. Build DiffDrive scene (dynamic_clear)")]
        public static void BuildSceneDynamicClear()
        {
            BuildSceneInternal(DiffDriveScenarioKind.DynamicClear);
        }

        static DiffDriveScenarioKind ResolveScenarioFromEnvironment()
        {
            string value = Environment.GetEnvironmentVariable(ScenarioEnvVar);
            if (string.IsNullOrWhiteSpace(value)) return DiffDriveScenarioKind.Plain;
            if (DiffDriveScenario.TryParse(value, out DiffDriveScenarioKind kind)) return kind;
            throw new ArgumentException(
                $"環境変数 {ScenarioEnvVar} の値が不正です: '{value}'（plain / obstacles / house / dynamic / dynamic_probe / dynamic_crossing_probe / dynamic_clear のいずれか）");
        }

        static void BuildSceneInternal(DiffDriveScenarioKind scenario)
        {
            Directory.CreateDirectory(Path.Combine(Application.dataPath, SceneDirFullPath));

            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);

            var rosGo = new GameObject("ROSConnection");
            var ros = rosGo.AddComponent<ROSConnection>();
            ros.RosIPAddress = "127.0.0.1";
            ros.RosPort = 10001;
            ros.ConnectOnStart = true;
            ros.ShowHud = false; // 状態表示は DiffDriveHud が担当する

            DiffDriveRoomBuilder.Build(DiffDriveRoomDimensions.BuilderDefaults, scenario);

            // 壁面マーカー（Sim Cam 地図化検証の環境側対策。素の壁では
            // カメラの視覚特徴が足りずループ閉じ込みが発火しないため、
            // 壁の内面に白黒模様を置く）。外せば素の部屋に戻る。
            var wallMarkers = new GameObject("WallMarkers");
            wallMarkers.AddComponent<DiffDriveWallMarkers>();

            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            GameObject vehicleRoot = vehicle.gameObject;

            var adapter = vehicleRoot.AddComponent<DiffDriveVehicleAdapter>();
            adapter.vehicle = vehicle;

            var pico = vehicleRoot.AddComponent<VirtualPicoBehaviour>();
            var picoSo = new SerializedObject(pico);
            picoSo.FindProperty("vehicleComponent").objectReferenceValue = adapter;
            picoSo.FindProperty("useVehicleFeedback").boolValue = true;
            picoSo.ApplyModifiedPropertiesWithoutUndo();

            // /sim/reset の受け手（共通手順）。車体・仮想Pico・アダプタを初期状態へ戻す
            var resetTarget = vehicleRoot.AddComponent<DiffDriveSimResetTarget>();
            resetTarget.vehicle = vehicle;
            resetTarget.pico = pico;
            resetTarget.adapter = adapter;

            var resetGo = new GameObject("SimResetService");
            resetGo.AddComponent<SimResetService>();

            vehicleRoot.AddComponent<DiffDriveClockPublisher>();

            // 評価専用の真値（実際の姿勢）を /sim/truth に出す。推定の入力には使わない
            vehicleRoot.AddComponent<DiffDriveTruthPublisher>();

            var profileLoader = vehicleRoot.AddComponent<DiffDriveProfileLoader>();
            profileLoader.vehicle = vehicle;

            if (vehicle.laserFrame != null)
            {
                var lidar = vehicle.laserFrame.gameObject.AddComponent<DiffDriveLidarPublisher>();
                lidar.ignoredRoot = vehicleRoot.transform; // 自機のコライダーを数えない
            }
            else
            {
                Debug.LogError("[DiffDrive] laser_frame が無いため LiDAR を配置できません");
            }

            // Pi Camera 相当のカメラ（Sim Cam 検証用）。光学中心を表す camera_frame を
            // 車体ルートの子に置き、描画用の Unity Camera と publisher を付ける。
            // 取り付け位置は DiffDriveCameraMath の暫定値（前面・上部）。
            var cameraFrame = new GameObject("camera_frame");
            cameraFrame.transform.SetParent(vehicleRoot.transform, false);
            cameraFrame.transform.localPosition = new Vector3(
                0f, DiffDriveCameraMath.DefaultMountUpM, DiffDriveCameraMath.DefaultMountForwardM);
            var sensorCamera = cameraFrame.AddComponent<Camera>();
            var cameraPublisher = cameraFrame.AddComponent<DiffDriveCameraPublisher>();
            cameraPublisher.sensorCamera = sensorCamera;

            // 超音波センサー（Sim Cam 検証用）。前方3本を設計配置する
            // （車体前面・上方 0.10 m・上向き 7 度、左右は横 ±0.05 m・振り角 ±45 度）。
            // 高さと傾きは床面反射に負けずに壁を測るための幾何設計
            // （diff-drive-robot の docs/sim-cam-sonar-mounting.md）。緊急停止と接触判定の入力になる。
            AddSonar(vehicleRoot.transform, "sonar_front_left_link", "/sonar/front_left",
                new Vector3(-DiffDriveSonarMath.DefaultMountSideM, DiffDriveSonarMath.DefaultMountUpM,
                    DiffDriveSonarMath.DefaultMountForwardM),
                -DiffDriveSonarMath.DefaultMountYawDeg);
            AddSonar(vehicleRoot.transform, "sonar_front_link", "/sonar/front",
                new Vector3(0f, DiffDriveSonarMath.DefaultMountUpM, DiffDriveSonarMath.DefaultMountForwardM),
                0f);
            AddSonar(vehicleRoot.transform, "sonar_front_right_link", "/sonar/front_right",
                new Vector3(DiffDriveSonarMath.DefaultMountSideM, DiffDriveSonarMath.DefaultMountUpM,
                    DiffDriveSonarMath.DefaultMountForwardM),
                DiffDriveSonarMath.DefaultMountYawDeg);

            var playerGo = new GameObject("DiffDrivePlayer");
            playerGo.AddComponent<DiffDrivePlayerConfig>();
            playerGo.AddComponent<DiffDriveHud>();

            var camera = Camera.main;
            if (camera != null)
            {
                camera.transform.position = new Vector3(0f, 3.0f, -3.4f);
                camera.transform.LookAt(new Vector3(0f, 0f, 0.4f));
            }

            EditorSceneManager.SaveScene(scene, ScenePath);
            AssetDatabase.SaveAssets();
            Debug.Log($"[DiffDrive] setup scene done path={ScenePath} scenario={DiffDriveScenario.Name(scenario)}");
        }

        static void AddSonar(Transform vehicleRoot, string frameName, string topic, Vector3 localPosition, float yawDeg)
        {
            var sonarGo = new GameObject(frameName);
            sonarGo.transform.SetParent(vehicleRoot, false);
            sonarGo.transform.localPosition = localPosition;
            // 上向きの傾きは X 回転の負方向（+Z 前方を +Y 側へ上げる）。
            sonarGo.transform.localRotation = Quaternion.Euler(
                -DiffDriveSonarMath.DefaultMountTiltDeg, yawDeg, 0f);
            var sonar = sonarGo.AddComponent<DiffDriveSonarPublisher>();
            sonar.topic = topic;
            sonar.frameId = frameName;
            sonar.ignoredRoot = vehicleRoot; // 自機のコライダーを数えない
        }

        [MenuItem("Robots/DiffDrive/Player/2. Build DDPlayer (macOS)")]
        public static void BuildMacPlayer()
        {
            if (!File.Exists(Path.Combine(Application.dataPath, SceneDirFullPath, "DiffDrive.unity")))
                BuildScene();

            string originalProductName = PlayerSettings.productName;
            UnityEditor.Build.Reporting.BuildReport report;
            try
            {
                PlayerSettings.productName = PlayerProductName;
                var opts = new BuildPlayerOptions
                {
                    scenes = new[] { ScenePath },
                    locationPathName = PlayerPath,
                    target = BuildTarget.StandaloneOSX,
                    options = BuildOptions.Development,
                };
                report = BuildPipeline.BuildPlayer(opts);
            }
            finally
            {
                PlayerSettings.productName = originalProductName;
                AssetDatabase.SaveAssets();
            }
            Debug.Log($"[DiffDrive] setup player_build result={report.summary.result} errors={report.summary.totalErrors} " +
                      $"size={report.summary.totalSize} path={PlayerPath}");
            if (Application.isBatchMode && report.summary.result != UnityEditor.Build.Reporting.BuildResult.Succeeded)
                EditorApplication.Exit(1);
        }
    }
}
