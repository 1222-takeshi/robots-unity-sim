// 上向き合わせと地面コライダを検証用プレイヤーで確認する。
// 読み込み完了を待ち、5 視点のスクリーンショットを撮った後、プローブを落として
// 地面で静止する位置を記録して終了する。
// 出力先はコマンドライン引数 -reconOut <dir>（省略時は persistentDataPath/recon-out）。
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using GaussianSplatting.Runtime;
using UnityEngine;
using Debug = UnityEngine.Debug;

namespace Robots.Environments.Recon
{
    [RequireComponent(typeof(Camera))]
    public class ReconEnvironmentCheck : MonoBehaviour
    {
        const string OutputArgument = "-reconOut";
        const float LoadTimeoutSeconds = 120f;
        const float ScreenshotTimeoutSeconds = 10f;
        const float SettleSpeed = 0.01f;
        const float SettleSeconds = 0.5f;
        const float ProbeTimeoutSeconds = 20f;
        const float FallThroughDepth = 5f;
        const string ProbeScreenshotName = "probe_view.png";

        // (方位角, 仰角) [deg]
        static readonly Vector2[] Views =
        {
            new Vector2(0f, 20f),
            new Vector2(90f, 20f),
            new Vector2(180f, 20f),
            new Vector2(270f, 20f),
            new Vector2(45f, 45f),
        };

        public GaussianSplatRenderer splatRenderer;
        public Transform ground;
        public MeshRenderer groundProxy;
        public Rigidbody probe;
        public Light verificationLight;
        public float probeRadius;
        public float groundTopY;
        public float expectedRestY;
        public Vector3 upAxis;
        public float angleToDeclaredDeg;

        [Serializable]
        class Result
        {
            public bool success;
            public int splatCount;
            public Vector3 boundsCenter;
            public Vector3 boundsSize;
            public Vector3 upAxis;
            public float angleToDeclaredDeg;
            public float groundAlignmentErrorDeg;
            public float groundTopY;
            public float expectedRestY;
            public float probeStartY;
            public float probeRestY;
            public float probeDeltaY;
            public bool probeSettled;
            public List<string> screenshots = new List<string>();
            public int screenWidth;
            public int screenHeight;
            public string graphicsDeviceName;
            public string graphicsDeviceType;
            public long workingSetBytes;
            public string error;
        }

        readonly Result result = new Result();
        Camera orbitCamera;
        string outputDirectory;
        bool captured;

        void Awake()
        {
            // Gaussian Splatting の描画は MSAA に対応しない。
            QualitySettings.antiAliasing = 0;
            orbitCamera = GetComponent<Camera>();
            orbitCamera.allowMSAA = false;
            orbitCamera.nearClipPlane = 0.01f;
            orbitCamera.farClipPlane = 2000f;

            // 衝突形状の位置が splat と重ねて見えるように、代理メッシュを半透明にする。
            if (groundProxy != null)
            {
                var shader = Shader.Find("Legacy Shaders/Transparent/Diffuse");
                if (shader == null) shader = Shader.Find("Transparent/Diffuse");
                if (shader != null)
                    groundProxy.material = new Material(shader) { color = new Color(1f, 0.55f, 0.1f, 0.35f) };
                else
                    Debug.LogWarning("[Recon] 半透明シェーダが見つからないため、マテリアルを差し替えません");
            }
        }

        IEnumerator Start()
        {
            try
            {
                outputDirectory = ResolveOutputDirectory();
                Directory.CreateDirectory(outputDirectory);
                // 前回の結果が残っていると、今回の失敗を見落とすため消す。
                File.Delete(Path.Combine(outputDirectory, "result.json"));
                for (int i = 0; i < Views.Length; i++)
                    File.Delete(Path.Combine(outputDirectory, ScreenshotName(i)));
                File.Delete(Path.Combine(outputDirectory, ProbeScreenshotName));
            }
            catch (Exception e)
            {
                Finish("出力先を準備できません: " + e.Message);
                yield break;
            }

            if (splatRenderer == null || ground == null || groundProxy == null || probe == null)
            {
                Finish("splatRenderer / ground / groundProxy / probe が割り当てられていません");
                yield break;
            }

            float loadStart = Time.realtimeSinceStartup;
            while (true)
            {
                if (!string.IsNullOrEmpty(splatRenderer.loadError))
                {
                    Finish("読み込みに失敗しました: " + splatRenderer.loadError);
                    yield break;
                }
                if (!splatRenderer.isLoading && splatRenderer.HasValidRenderSetup && splatRenderer.splatCount > 0)
                    break;
                if (Time.realtimeSinceStartup - loadStart > LoadTimeoutSeconds)
                {
                    Finish($"読み込みが {LoadTimeoutSeconds} 秒以内に完了しません");
                    yield break;
                }
                yield return null;
            }

            var bounds = splatRenderer.localBounds;
            var center = splatRenderer.transform.TransformPoint(bounds.center);
            float radius = Mathf.Max(bounds.extents.magnitude * 1.6f, 1.0f);
            result.splatCount = splatRenderer.splatCount;
            result.boundsCenter = bounds.center;
            result.boundsSize = bounds.size;
            result.groundAlignmentErrorDeg = Vector3.Angle(ground.up, Vector3.up);

            for (int i = 0; i < Views.Length; i++)
            {
                PlaceCamera(center, radius, Views[i].x, Views[i].y);
                yield return Capture(ScreenshotName(i));
                if (!captured) yield break;
            }

            // プローブと地面が見えるように、地面上面中心の斜め上から見る。
            var topCenter = ground.position + ground.up * (ground.lossyScale.y * 0.5f);
            float dropDistance = probe.position.y - groundTopY;
            float viewDistance = Mathf.Max(probeRadius * 15f, dropDistance * 2.5f);
            // 光源は周回撮影の splat の写りに影響するため、ここから点ける。
            if (verificationLight != null) verificationLight.enabled = true;
            PlaceCamera(topCenter, viewDistance, 45f, 30f);

            string probeError = null;
            yield return DropProbe(error => probeError = error);

            yield return Capture(ProbeScreenshotName);
            if (!captured) yield break;

            Finish(probeError);
        }

        // プローブを落とし、静止するか打ち切るまで待つ。失敗の理由は done に渡す（成功は null）。
        IEnumerator DropProbe(Action<string> done)
        {
            result.probeStartY = probe.position.y;
            probe.isKinematic = false;

            // 時間は物理ステップで数える。描画フレームで数えると、物理が進む前の速度 0 を静止と誤る。
            var step = new WaitForFixedUpdate();
            float elapsed = 0f;
            float still = 0f;
            bool stopped = false;
            bool fellThrough = false;
            while (elapsed < ProbeTimeoutSeconds)
            {
                yield return step;
                elapsed += Time.fixedDeltaTime;
                if (probe.position.y < groundTopY - FallThroughDepth)
                {
                    fellThrough = true;
                    break;
                }
                still = probe.linearVelocity.magnitude < SettleSpeed ? still + Time.fixedDeltaTime : 0f;
                if (still >= SettleSeconds)
                {
                    stopped = true;
                    break;
                }
            }

            result.probeRestY = probe.position.y;
            result.probeDeltaY = result.probeRestY - expectedRestY;
            result.probeSettled = stopped && Mathf.Abs(result.probeDeltaY) <= probeRadius * 0.5f;

            if (result.probeSettled) done(null);
            else if (fellThrough) done("プローブが地面をすり抜けました");
            else if (!stopped) done($"プローブが {ProbeTimeoutSeconds} 秒以内に静止しません");
            else done("プローブの静止位置が期待値からずれています: " + result.probeDeltaY);
        }

        // スクリーンショットを 1 枚撮る。失敗したら Finish して captured を false にする。
        IEnumerator Capture(string fileName)
        {
            captured = false;
            yield return null;
            yield return null;

            string path = Path.Combine(outputDirectory, fileName);
            ScreenCapture.CaptureScreenshot(path);

            // 書き出しは非同期。カメラを動かす前、終了する前にファイルの出現を待つ。
            float captureStart = Time.realtimeSinceStartup;
            while (!File.Exists(path))
            {
                if (Time.realtimeSinceStartup - captureStart > ScreenshotTimeoutSeconds)
                {
                    Finish("スクリーンショットを保存できません: " + path);
                    yield break;
                }
                yield return null;
            }
            result.screenshots.Add(fileName);
            captured = true;
        }

        void PlaceCamera(Vector3 target, float distance, float azimuth, float elevation)
        {
            var direction = Quaternion.Euler(elevation, azimuth, 0f) * Vector3.back;
            transform.position = target + direction * distance;
            transform.LookAt(target);
        }

        static string ScreenshotName(int index) => $"aligned_view_{index}.png";

        static string ResolveOutputDirectory()
        {
            var args = Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == OutputArgument) return Path.GetFullPath(args[i + 1]);
            }
            return Path.Combine(Application.persistentDataPath, "recon-out");
        }

        void Finish(string error)
        {
            result.success = error == null;
            result.error = error ?? "";
            result.upAxis = upAxis;
            result.angleToDeclaredDeg = angleToDeclaredDeg;
            result.groundTopY = groundTopY;
            result.expectedRestY = expectedRestY;
            result.screenWidth = Screen.width;
            result.screenHeight = Screen.height;
            result.graphicsDeviceName = SystemInfo.graphicsDeviceName;
            result.graphicsDeviceType = SystemInfo.graphicsDeviceType.ToString();
            using (var process = Process.GetCurrentProcess())
                result.workingSetBytes = process.WorkingSet64;

            if (error != null) Debug.LogError("[Recon] " + error);
            try
            {
                string path = Path.Combine(outputDirectory, "result.json");
                File.WriteAllText(path, JsonUtility.ToJson(result, true));
                Debug.Log("[Recon] result written: " + path);
            }
            catch (Exception e)
            {
                result.success = false;
                Debug.LogError("[Recon] result.json を書けません: " + e.Message);
            }

            if (Application.isEditor)
                Debug.Log("[Recon] finished, success=" + result.success);
            else
                Application.Quit(result.success ? 0 : 2);
        }
    }
}
