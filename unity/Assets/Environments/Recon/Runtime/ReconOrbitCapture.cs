// 3D Gaussian Splatting の PLY 取り込みを検証用プレイヤーで確認する。
// 読み込み完了を待ち、5 視点のスクリーンショットと描画負荷を記録して終了する。
// 出力先はコマンドライン引数 -reconOut <dir>（省略時は persistentDataPath/recon-out）。
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using GaussianSplatting.Runtime;
using UnityEngine;
using UnityEngine.Profiling;
using Debug = UnityEngine.Debug;

namespace Robots.Environments.Recon
{
    [RequireComponent(typeof(Camera))]
    public class ReconOrbitCapture : MonoBehaviour
    {
        const string OutputArgument = "-reconOut";
        const float LoadTimeoutSeconds = 120f;
        const float ScreenshotTimeoutSeconds = 10f;
        const float WarmupSeconds = 0.5f;
        const float MeasureSeconds = 5f;
        const float OrbitDegreesPerSecond = 30f;
        const float MeasureElevation = 20f;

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

        [Serializable]
        class Result
        {
            public bool success;
            public int splatCount;
            public Vector3 boundsCenter;
            public Vector3 boundsSize;
            public int screenWidth;
            public int screenHeight;
            public string graphicsDeviceName;
            public string graphicsDeviceType;
            public float avgFps;
            public float avgFrameMs;
            public float maxFrameMs;
            public long workingSetBytes;
            public long totalAllocatedBytes;
            public List<string> screenshots = new List<string>();
            public string error;
        }

        readonly Result result = new Result();
        Camera orbitCamera;
        string outputDirectory;
        Vector3 center;
        float radius;

        void Awake()
        {
            // Gaussian Splatting の描画は MSAA に対応しない。
            QualitySettings.antiAliasing = 0;
            QualitySettings.vSyncCount = 0; // 描画負荷を測るため垂直同期で頭打ちにしない
            orbitCamera = GetComponent<Camera>();
            orbitCamera.allowMSAA = false;
            orbitCamera.nearClipPlane = 0.01f;
            orbitCamera.farClipPlane = 2000f;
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
            }
            catch (Exception e)
            {
                Finish("出力先を準備できません: " + e.Message);
                yield break;
            }

            if (splatRenderer == null)
            {
                Finish("splatRenderer が割り当てられていません");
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
            center = splatRenderer.transform.TransformPoint(bounds.center);
            radius = Mathf.Max(bounds.extents.magnitude * 1.6f, 1.0f);
            result.splatCount = splatRenderer.splatCount;
            result.boundsCenter = bounds.center;
            result.boundsSize = bounds.size;

            for (int i = 0; i < Views.Length; i++)
            {
                PlaceCamera(Views[i].x, Views[i].y);
                yield return null;
                yield return null;

                string fileName = ScreenshotName(i);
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
            }

            yield return MeasureFrameTimes();
            Finish(null);
        }

        // 周回しながらフレーム時間を測る。垂直同期などの設定は変えないため、
        // 値は表示側の上限を含む。
        IEnumerator MeasureFrameTimes()
        {
            float azimuth = 0f;
            float warmup = 0f;
            while (warmup < WarmupSeconds)
            {
                PlaceCamera(azimuth, MeasureElevation);
                yield return null;
                warmup += Time.unscaledDeltaTime;
                azimuth += OrbitDegreesPerSecond * Time.unscaledDeltaTime;
            }

            float total = 0f;
            float max = 0f;
            int frames = 0;
            while (total < MeasureSeconds)
            {
                PlaceCamera(azimuth, MeasureElevation);
                yield return null;
                float delta = Time.unscaledDeltaTime;
                total += delta;
                max = Mathf.Max(max, delta);
                frames++;
                azimuth += OrbitDegreesPerSecond * delta;
            }

            result.avgFps = frames / total;
            result.avgFrameMs = total / frames * 1000f;
            result.maxFrameMs = max * 1000f;
        }

        void PlaceCamera(float azimuth, float elevation)
        {
            var direction = Quaternion.Euler(elevation, azimuth, 0f) * Vector3.back;
            transform.position = center + direction * radius;
            transform.LookAt(center);
        }

        static string ScreenshotName(int index) => $"view_{index}.png";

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
            result.screenWidth = Screen.width;
            result.screenHeight = Screen.height;
            result.graphicsDeviceName = SystemInfo.graphicsDeviceName;
            result.graphicsDeviceType = SystemInfo.graphicsDeviceType.ToString();
            using (var process = Process.GetCurrentProcess())
                result.workingSetBytes = process.WorkingSet64;
            result.totalAllocatedBytes = Profiler.GetTotalAllocatedMemoryLong();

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
