// 再構成環境でのシナリオ実行を検証用プレイヤーで記録する。車両の制御には干渉しない。
// 読み込み完了を待って開始姿勢とスクリーンショットを記録し、終了時（プレイヤーの終了、または
// 開始から一定時間の経過のうち早い方）に終了姿勢、スクリーンショット、result.json を書く。
// 出力先はコマンドライン引数 -reconOut <dir>（省略時は persistentDataPath/recon-out）。
using System;
using System.Collections;
using System.IO;
using GaussianSplatting.Runtime;
using UnityEngine;

namespace Robots.Environments.Recon
{
    [RequireComponent(typeof(Camera))]
    public class ReconScenarioCheck : MonoBehaviour
    {
        const string OutputArgument = "-reconOut";
        const float LoadTimeoutSeconds = 120f;
        const float RecordSeconds = 180f;
        const string ResultName = "result.json";
        const string StartScreenshotName = "scenario_start.png";
        const string EndScreenshotName = "scenario_end.png";

        public GaussianSplatRenderer splatRenderer;
        public Transform vehicle;
        public Transform ground;
        public float scaleFactor;

        // 位置はワールド座標 [m]、yawDeg は Unity の Y 軸まわり（上から見て時計回りが正）。
        [Serializable]
        class PoseRecord
        {
            public float x;
            public float y;
            public float z;
            public float yawDeg;
        }

        // 開始時の車両フレームでの変位。ROS と同じく x=前方、y=左、z=上、yaw は反時計回りが正。
        [Serializable]
        class Displacement
        {
            public float dx;
            public float dy;
            public float dz;
            public float dyawDeg;
        }

        [Serializable]
        class Result
        {
            public bool success;
            public int splatCount;
            public float scaleFactor;
            public float groundExtentM_u;
            public float groundExtentM_v;
            public float groundTopY;
            public PoseRecord vehicleStart = new PoseRecord();
            public PoseRecord vehicleEnd = new PoseRecord();
            public Displacement vehicleDisplacement = new Displacement();
            public float elapsedSeconds;
            public int screenWidth;
            public int screenHeight;
            public string graphicsDeviceName;
            public string error;
        }

        readonly Result result = new Result();
        Camera viewCamera;
        string outputDirectory;
        Vector3 startPosition;
        float startYawDeg;
        float startTime;
        bool recording;
        bool finished;

        void Awake()
        {
            // Gaussian Splatting の描画は MSAA に対応しない。
            QualitySettings.antiAliasing = 0;
            viewCamera = GetComponent<Camera>();
            viewCamera.allowMSAA = false;
        }

        IEnumerator Start()
        {
            try
            {
                outputDirectory = ResolveOutputDirectory();
                Directory.CreateDirectory(outputDirectory);
                // 前回の結果が残っていると、今回の失敗を見落とすため消す。
                File.Delete(Path.Combine(outputDirectory, ResultName));
                File.Delete(Path.Combine(outputDirectory, StartScreenshotName));
                File.Delete(Path.Combine(outputDirectory, EndScreenshotName));
            }
            catch (Exception e)
            {
                Abort("出力先を準備できません: " + e.Message);
                yield break;
            }

            if (splatRenderer == null || vehicle == null || ground == null)
            {
                Abort("splatRenderer / vehicle / ground が割り当てられていません");
                yield break;
            }

            float loadStart = Time.realtimeSinceStartup;
            while (true)
            {
                if (!string.IsNullOrEmpty(splatRenderer.loadError))
                {
                    Abort("読み込みに失敗しました: " + splatRenderer.loadError);
                    yield break;
                }
                if (!splatRenderer.isLoading && splatRenderer.HasValidRenderSetup && splatRenderer.splatCount > 0)
                    break;
                if (Time.realtimeSinceStartup - loadStart > LoadTimeoutSeconds)
                {
                    Abort($"読み込みが {LoadTimeoutSeconds} 秒以内に完了しません");
                    yield break;
                }
                yield return null;
            }
            result.splatCount = splatRenderer.splatCount;

            yield return null;
            yield return null;

            startPosition = vehicle.position;
            startYawDeg = vehicle.eulerAngles.y;
            startTime = Time.realtimeSinceStartup;
            Record(result.vehicleStart);
            recording = true;

            // 開始のスクリーンショットは、シナリオを始めてよい合図を兼ねる。
            if (!TryCapture(StartScreenshotName, out string error))
                Abort(error);
        }

        void LateUpdate()
        {
            if (recording && !finished && Time.realtimeSinceStartup - startTime >= RecordSeconds)
                Finish(null);
        }

        void OnApplicationQuit()
        {
            if (!finished)
                Finish(recording ? null : "読み込みの完了前に終了しました");
        }

        // 記録を続けられない失敗。結果を書いてプレイヤーを終了する。
        void Abort(string error)
        {
            if (finished) return;
            Finish(error);
            if (!Application.isEditor) Application.Quit(2);
        }

        // 終了記録は一度だけ書く。時間経過で書いた後もプレイヤーは動かし続ける。
        void Finish(string error)
        {
            finished = true;

            if (recording)
            {
                Record(result.vehicleEnd);
                Vector3 delta = Quaternion.Euler(0f, -startYawDeg, 0f) * (vehicle.position - startPosition);
                // Unity（x=右、y=上、z=前方）から ROS（x=前方、y=左、z=上）へ写す。
                result.vehicleDisplacement.dx = delta.z;
                result.vehicleDisplacement.dy = -delta.x;
                result.vehicleDisplacement.dz = delta.y;
                result.vehicleDisplacement.dyawDeg = -Mathf.DeltaAngle(startYawDeg, vehicle.eulerAngles.y);
                result.elapsedSeconds = Time.realtimeSinceStartup - startTime;
                if (!TryCapture(EndScreenshotName, out string captureError) && error == null)
                    error = captureError;
            }

            result.success = error == null;
            result.error = error ?? "";
            result.scaleFactor = scaleFactor;
            if (ground != null)
            {
                result.groundExtentM_u = ground.lossyScale.x;
                result.groundExtentM_v = ground.lossyScale.z;
                result.groundTopY = ground.position.y + ground.lossyScale.y * 0.5f;
            }
            result.screenWidth = Screen.width;
            result.screenHeight = Screen.height;
            result.graphicsDeviceName = SystemInfo.graphicsDeviceName;

            if (error != null) Debug.LogError("[Recon] " + error);
            try
            {
                string path = Path.Combine(outputDirectory, ResultName);
                File.WriteAllText(path, JsonUtility.ToJson(result, true));
                Debug.Log("[Recon] result written: " + path);
            }
            catch (Exception e)
            {
                Debug.LogError("[Recon] result.json を書けません: " + e.Message);
            }
        }

        void Record(PoseRecord record)
        {
            Vector3 position = vehicle.position;
            record.x = position.x;
            record.y = position.y;
            record.z = position.z;
            record.yawDeg = Mathf.DeltaAngle(0f, vehicle.eulerAngles.y);
        }

        // 終了処理中は非同期の ScreenCapture が書き出されないため、カメラを描画して同期で PNG を書く。
        // 画面表示の HUD（IMGUI）は写らない。
        bool TryCapture(string fileName, out string error)
        {
            error = null;
            RenderTexture target = null;
            Texture2D image = null;
            var previousTarget = viewCamera.targetTexture;
            var previousActive = RenderTexture.active;
            try
            {
                int width = Screen.width;
                int height = Screen.height;
                target = RenderTexture.GetTemporary(width, height, 24, RenderTextureFormat.ARGB32);
                viewCamera.targetTexture = target;
                viewCamera.Render();
                RenderTexture.active = target;
                image = new Texture2D(width, height, TextureFormat.RGB24, false);
                image.ReadPixels(new Rect(0, 0, width, height), 0, 0);
                image.Apply();
                File.WriteAllBytes(Path.Combine(outputDirectory, fileName), image.EncodeToPNG());
                return true;
            }
            catch (Exception e)
            {
                error = "スクリーンショットを保存できません: " + fileName + ": " + e.Message;
                return false;
            }
            finally
            {
                viewCamera.targetTexture = previousTarget;
                RenderTexture.active = previousActive;
                if (target != null) RenderTexture.ReleaseTemporary(target);
                if (image != null) Destroy(image);
            }
        }

        static string ResolveOutputDirectory()
        {
            var args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == OutputArgument) return Path.GetFullPath(args[i + 1]);
            }
            return Path.Combine(Application.persistentDataPath, "recon-out");
        }
    }
}
