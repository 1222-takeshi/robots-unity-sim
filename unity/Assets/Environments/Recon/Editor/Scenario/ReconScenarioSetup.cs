// 再構成環境に DiffDrive 車両を置いたシナリオ実行用シーンと、検証用 Mac プレイヤーをコードから生成する
// Editor 補助。splat と地面コライダの作り方は ReconEnvironmentSetup と、車両まわりの部品構成は
// DiffDriveProjectSetup.BuildScene と揃える。
// PLY はリポジトリに入れず、環境変数 RECON_PLY_PATH の絶対パスを実行時に読み込む。
// 上向きと地面平面は tools/sim2real/recon_up_axis.py の出力 JSON（RECON_ALIGN_JSON）から取る。
// 何度実行しても新規シーンから作り直す。
// DiffDrive のアセンブリを参照するため、Editor 直下とは別の asmdef に置く。
using System;
using System.Globalization;
using System.IO;
using GaussianSplatting.Runtime;
using Robots.DiffDrive;
using Robots.DiffDrive.Vehicle;
using Robots.SimCommon;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;

namespace Robots.Environments.Recon.Editor
{
    public static class ReconScenarioSetup
    {
        const string ScenePath = "Assets/Environments/Recon/Scenes/ReconScenario.unity";
        const string PlyPathVariable = "RECON_PLY_PATH";
        const string AlignJsonVariable = "RECON_ALIGN_JSON";
        const string BuildPathVariable = "RECON_BUILD_PATH";
        const string ThicknessVariable = "RECON_GROUND_THICKNESS";
        const string ExtentVariable = "RECON_GROUND_EXTENT_M";
        // 地面の厚みは ReconEnvironmentSetup と同じく PLY の座標単位（スケール前）で扱う。
        const float DefaultThickness = 1.0f;
        const float DefaultExtentMeters = 6.0f;
        const float CameraFieldOfView = 60f;
        const float CameraElevationDeg = 50f;

        // recon_up_axis.py の出力のうち、シーン生成に使う項目。名前は JSON のキーと一致させる。
        [Serializable]
        class Alignment
        {
            public float[] up_axis;
            public float[] ground_center;
            public float[] axis_u;
            public float[] axis_v;
            public float[] range_u;
            public float[] range_v;
        }

        [MenuItem("Robots/Environments/Recon/Setup scenario scene")]
        public static void SetupScene()
        {
            TrySetupScene();
        }

        [MenuItem("Robots/Environments/Recon/Build scenario Mac player")]
        public static void BuildMacPlayer()
        {
            if (!File.Exists(ScenePath) && !TrySetupScene()) return;

            string buildPath = System.Environment.GetEnvironmentVariable(BuildPathVariable);
            if (string.IsNullOrEmpty(buildPath))
            {
                Debug.Log($"[Recon] {BuildPathVariable} が未指定のため、プレイヤーはビルドしません（シーン: {ScenePath}）");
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

        static bool TrySetupScene()
        {
            string plyPath = System.Environment.GetEnvironmentVariable(PlyPathVariable);
            if (string.IsNullOrEmpty(plyPath))
            {
                Fail(PlyPathVariable + " に PLY の絶対パスを指定してください");
                return false;
            }
            string jsonPath = System.Environment.GetEnvironmentVariable(AlignJsonVariable);
            if (string.IsNullOrEmpty(jsonPath))
            {
                Fail(AlignJsonVariable + " に recon_up_axis.py の出力 JSON を指定してください");
                return false;
            }

            Alignment alignment;
            try
            {
                alignment = JsonUtility.FromJson<Alignment>(File.ReadAllText(jsonPath));
            }
            catch (Exception e)
            {
                Fail("JSON を読めません: " + jsonPath + ": " + e.Message);
                return false;
            }
            if (alignment == null || !HasLength(alignment.up_axis, 3) || !HasLength(alignment.ground_center, 3) ||
                !HasLength(alignment.axis_u, 3) || !HasLength(alignment.axis_v, 3) ||
                !HasLength(alignment.range_u, 2) || !HasLength(alignment.range_v, 2))
            {
                Fail("JSON の項目が足りません: " + jsonPath);
                return false;
            }

            float widthU = alignment.range_u[1] - alignment.range_u[0];
            float widthV = alignment.range_v[1] - alignment.range_v[0];
            if (widthU <= 0f || widthV <= 0f)
            {
                Fail("range_u / range_v の幅が正ではありません");
                return false;
            }

            if (!TryReadFloat(ThicknessVariable, DefaultThickness, out float thickness)) return false;
            if (!TryReadFloat(ExtentVariable, DefaultExtentMeters, out float extentMeters)) return false;
            if (thickness <= 0f || extentMeters <= 0f)
            {
                Fail($"{ThicknessVariable} と {ExtentVariable} は正にしてください");
                return false;
            }

            Vector3 up = ToVector3(alignment.up_axis).normalized;
            Vector3 axisU = ToVector3(alignment.axis_u).normalized;
            Vector3 axisV = ToVector3(alignment.axis_v).normalized;
            // 最小回転で上向きを +Y に合わせる（ヨーは定まらない）。
            var splatRotation = Quaternion.FromToRotation(up, Vector3.up);

            // 車両の前進は Unity のローカル +Z（DiffDriveKinematics.ForwardFromYaw）なので、
            // 回転後の axis_u を向くヨーを与える。
            Vector3 forward = Vector3.ProjectOnPlane(splatRotation * axisU, Vector3.up);
            if (forward.sqrMagnitude < 1e-6f)
            {
                Fail("axis_u が上向きと平行なため、車両の向きを決められません");
                return false;
            }
            float vehicleYawDeg = Mathf.Atan2(forward.x, forward.z) * Mathf.Rad2Deg;

            // 手動実行では、開いているシーンの未保存の変更を黙って捨てない。
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
                return false;

            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            // 地面の長辺が extentMeters [m] になるように、環境側だけを一様に拡大縮小する。
            float scale = extentMeters / Mathf.Max(widthU, widthV);
            float midU = (alignment.range_u[0] + alignment.range_u[1]) * 0.5f;
            float midV = (alignment.range_v[0] + alignment.range_v[1]) * 0.5f;
            Vector3 localTopCenter = ToVector3(alignment.ground_center) + axisU * midU + axisV * midV;

            // 地面上面の中心がワールド原点に来るように環境を平行移動する。
            // DiffDriveProfileLoader は車両ルートの高さを車輪半径（床が y=0 の前提）に書き直すため、
            // 床を y=0 に置かないと車両が地面から浮くか沈む。
            var environment = new GameObject("ReconEnvironment");
            environment.transform.localScale = Vector3.one * scale;
            environment.transform.position = -(splatRotation * localTopCenter) * scale;

            var splatObject = new GameObject("GaussianSplat");
            splatObject.transform.SetParent(environment.transform, false);
            splatObject.transform.localRotation = splatRotation;
            var splatRenderer = splatObject.AddComponent<GaussianSplatRenderer>();
            splatRenderer.m_SourcePath = plyPath;

            // 列が (axis_u, up_axis, axis_v) の基底。axis_v = cross(axis_u, up) なので回転で表せる。
            var basisRotation = Quaternion.LookRotation(axisV, up);
            var groundObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            groundObject.name = "GroundCollider";
            groundObject.transform.SetParent(environment.transform, false);
            groundObject.transform.localRotation = splatRotation * basisRotation;
            // 上面が地面平面に一致するように、厚みの半分だけ下げる。
            groundObject.transform.localPosition = splatRotation * (localTopCenter - up * (thickness * 0.5f));
            groundObject.transform.localScale = new Vector3(widthU, thickness, widthV);

            var proxyShader = Shader.Find("Legacy Shaders/Transparent/Diffuse");
            if (proxyShader == null) proxyShader = Shader.Find("Transparent/Diffuse");
            if (proxyShader == null)
            {
                Fail("半透明シェーダが見つかりません");
                return false;
            }
            groundObject.GetComponent<MeshRenderer>().sharedMaterial =
                new Material(proxyShader) { color = new Color(1f, 0.55f, 0.1f, 0.35f) };

            // 平行光源は splat の写りを暗くするため置かない（ReconEnvironmentSetup の所見）。
            // 車両と地面が黒くつぶれないように、環境光だけを与える。
            RenderSettings.ambientMode = AmbientMode.Flat;
            RenderSettings.ambientLight = Color.white;

            var rosGo = new GameObject("ROSConnection");
            var ros = rosGo.AddComponent<ROSConnection>();
            ros.RosIPAddress = "127.0.0.1";
            ros.RosPort = 10001;
            ros.ConnectOnStart = true;
            ros.ShowHud = false; // 状態表示は DiffDriveHud が担当する

            GameObject vehicleRoot = BuildVehicle(vehicleYawDeg);

            var playerGo = new GameObject("DiffDrivePlayer");
            playerGo.AddComponent<DiffDrivePlayerConfig>();
            playerGo.AddComponent<DiffDriveHud>();

            // 地面の対角の半分を包む球が画角に収まる距離から、地面中心を見下ろす。
            // 車両の前進が画面の右向きになるように、前進方向の真横から見る。
            float groundRadius = 0.5f * scale * Mathf.Sqrt(widthU * widthU + widthV * widthV);
            float distance = groundRadius / Mathf.Sin(CameraFieldOfView * 0.5f * Mathf.Deg2Rad);
            var cameraObject = new GameObject("Main Camera");
            cameraObject.tag = "MainCamera";
            var camera = cameraObject.AddComponent<Camera>();
            camera.fieldOfView = CameraFieldOfView;
            camera.nearClipPlane = 0.01f;
            camera.farClipPlane = 2000f;
            camera.allowMSAA = false;
            var viewRotation = Quaternion.Euler(CameraElevationDeg, vehicleYawDeg - 90f, 0f);
            cameraObject.transform.SetPositionAndRotation(viewRotation * Vector3.back * distance, viewRotation);

            var check = cameraObject.AddComponent<ReconScenarioCheck>();
            check.splatRenderer = splatRenderer;
            check.vehicle = vehicleRoot.transform;
            check.ground = groundObject.transform;
            check.scaleFactor = scale;

            Directory.CreateDirectory(Path.GetDirectoryName(ScenePath));
            AssetDatabase.Refresh();
            if (!EditorSceneManager.SaveScene(scene, ScenePath))
            {
                Fail("シーンを保存できません: " + ScenePath);
                return false;
            }
            Debug.Log($"[Recon] scenario scene saved: {ScenePath} scale={scale} " +
                      $"groundExtentM=({widthU * scale}, {widthV * scale}) vehicleYawDeg={vehicleYawDeg}");
            return true;
        }

        // 車両ルートの部品構成と設定は DiffDriveProjectSetup.BuildScene と同じにする。
        static GameObject BuildVehicle(float yawDeg)
        {
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            GameObject vehicleRoot = vehicle.gameObject;
            // Builder はルート（車軸中心の base_link）を高さ = 車輪半径に置く。地面上面は y=0 なので、
            // base_footprint が地面中心に乗る。車体は transform を直接動かすため、親は付けない。
            vehicleRoot.transform.rotation = Quaternion.Euler(0f, yawDeg, 0f);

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

            var profileLoader = vehicleRoot.AddComponent<DiffDriveProfileLoader>();
            profileLoader.vehicle = vehicle;

            if (vehicle.laserFrame != null)
            {
                var lidar = vehicle.laserFrame.gameObject.AddComponent<DiffDriveLidarPublisher>();
                lidar.ignoredRoot = vehicleRoot.transform; // 自機のコライダーを数えない
            }
            else
            {
                Debug.LogError("[Recon] laser_frame が無いため LiDAR を配置できません");
            }
            return vehicleRoot;
        }

        static bool HasLength(float[] values, int length) => values != null && values.Length == length;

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
