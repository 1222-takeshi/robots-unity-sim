// 上向き合わせと地面コライダの確認シーン、検証用 Mac プレイヤーをコードから生成する Editor 補助。
// PLY はリポジトリに入れず、環境変数 RECON_PLY_PATH の絶対パスを実行時に読み込む。
// 上向きと地面平面は tools/sim2real/recon_up_axis.py の出力 JSON（RECON_ALIGN_JSON）から取る。
// 何度実行しても新規シーンから作り直す。
using System;
using System.Globalization;
using System.IO;
using GaussianSplatting.Runtime;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.Environments.Recon.Editor
{
    public static class ReconEnvironmentSetup
    {
        const string ScenePath = "Assets/Environments/Recon/Scenes/ReconEnvironment.unity";
        const string PlyPathVariable = "RECON_PLY_PATH";
        const string AlignJsonVariable = "RECON_ALIGN_JSON";
        const string BuildPathVariable = "RECON_BUILD_PATH";
        const string ThicknessVariable = "RECON_GROUND_THICKNESS";
        const string ProbeRadiusVariable = "RECON_PROBE_RADIUS";
        const string ProbeDropVariable = "RECON_PROBE_DROP";
        const float DefaultThickness = 1.0f;
        const float ProbeRadiusRatio = 0.02f;
        const float ProbeDropRatio = 10f;

        // recon_up_axis.py の出力のうち、シーン生成に使う項目。名前は JSON のキーと一致させる。
        [Serializable]
        class Alignment
        {
            public float[] up_axis;
            public float angle_to_declared_deg;
            public float[] ground_center;
            public float[] axis_u;
            public float[] axis_v;
            public float[] range_u;
            public float[] range_v;
        }

        [MenuItem("Robots/Environments/Recon/Setup environment scene")]
        public static void SetupScene()
        {
            string plyPath = System.Environment.GetEnvironmentVariable(PlyPathVariable);
            if (string.IsNullOrEmpty(plyPath))
            {
                Fail(PlyPathVariable + " に PLY の絶対パスを指定してください");
                return;
            }
            string jsonPath = System.Environment.GetEnvironmentVariable(AlignJsonVariable);
            if (string.IsNullOrEmpty(jsonPath))
            {
                Fail(AlignJsonVariable + " に recon_up_axis.py の出力 JSON を指定してください");
                return;
            }

            Alignment alignment;
            try
            {
                alignment = JsonUtility.FromJson<Alignment>(File.ReadAllText(jsonPath));
            }
            catch (Exception e)
            {
                Fail("JSON を読めません: " + jsonPath + ": " + e.Message);
                return;
            }
            if (alignment == null || !HasLength(alignment.up_axis, 3) || !HasLength(alignment.ground_center, 3) ||
                !HasLength(alignment.axis_u, 3) || !HasLength(alignment.axis_v, 3) ||
                !HasLength(alignment.range_u, 2) || !HasLength(alignment.range_v, 2))
            {
                Fail("JSON の項目が足りません: " + jsonPath);
                return;
            }

            float widthU = alignment.range_u[1] - alignment.range_u[0];
            float widthV = alignment.range_v[1] - alignment.range_v[0];
            if (widthU <= 0f || widthV <= 0f)
            {
                Fail("range_u / range_v の幅が正ではありません");
                return;
            }

            if (!TryReadFloat(ThicknessVariable, DefaultThickness, out float thickness)) return;
            if (!TryReadFloat(ProbeRadiusVariable, 0f, out float probeRadius)) return;
            if (probeRadius == 0f) probeRadius = Mathf.Max(widthU, widthV) * ProbeRadiusRatio;
            if (!TryReadFloat(ProbeDropVariable, probeRadius * ProbeDropRatio, out float dropHeight)) return;
            if (thickness <= 0f || probeRadius <= 0f || dropHeight < 0f)
            {
                Fail($"{ThicknessVariable} と {ProbeRadiusVariable} は正、{ProbeDropVariable} は 0 以上にしてください");
                return;
            }

            // 手動実行では、開いているシーンの未保存の変更を黙って捨てない。
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
                return;

            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            Vector3 up = ToVector3(alignment.up_axis).normalized;
            Vector3 axisU = ToVector3(alignment.axis_u).normalized;
            Vector3 axisV = ToVector3(alignment.axis_v).normalized;
            // 最小回転で上向きを +Y に合わせる（ヨーは定まらない）。
            var splatRotation = Quaternion.FromToRotation(up, Vector3.up);

            var splatObject = new GameObject("GaussianSplat");
            splatObject.transform.rotation = splatRotation;
            var splatRenderer = splatObject.AddComponent<GaussianSplatRenderer>();
            splatRenderer.m_SourcePath = plyPath;

            // 列が (axis_u, up_axis, axis_v) の基底。axis_v = cross(axis_u, up) なので回転で表せる。
            var basisRotation = Quaternion.LookRotation(axisV, up);
            float midU = (alignment.range_u[0] + alignment.range_u[1]) * 0.5f;
            float midV = (alignment.range_v[0] + alignment.range_v[1]) * 0.5f;
            Vector3 localTopCenter = ToVector3(alignment.ground_center) + axisU * midU + axisV * midV;
            Vector3 topCenter = splatRotation * localTopCenter;

            var groundObject = GameObject.CreatePrimitive(PrimitiveType.Cube);
            groundObject.name = "GroundCollider";
            groundObject.transform.rotation = splatRotation * basisRotation;
            // 上面が地面平面に一致するように、厚みの半分だけ下げる。
            groundObject.transform.position = splatRotation * (localTopCenter - up * (thickness * 0.5f));
            groundObject.transform.localScale = new Vector3(widthU, thickness, widthV);
            float groundTopY = topCenter.y;

            // 半透明の差し替えは実行時に行うが、シェーダはシーンから参照されないと
            // プレイヤーに含まれないため、ここでも同じシェーダのマテリアルを割り当てる。
            var groundProxy = groundObject.GetComponent<MeshRenderer>();
            var proxyShader = Shader.Find("Legacy Shaders/Transparent/Diffuse");
            if (proxyShader == null) proxyShader = Shader.Find("Transparent/Diffuse");
            if (proxyShader == null)
            {
                Fail("半透明シェーダが見つかりません");
                return;
            }
            groundProxy.sharedMaterial = new Material(proxyShader) { color = new Color(1f, 0.55f, 0.1f, 0.35f) };

            var probeObject = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            probeObject.name = "ProbeSphere";
            probeObject.transform.localScale = Vector3.one * (2f * probeRadius);
            probeObject.transform.position = topCenter + Vector3.up * (dropHeight + probeRadius);
            var probe = probeObject.AddComponent<Rigidbody>();
            probe.isKinematic = true; // 落下の開始は ReconEnvironmentCheck が制御する

            var cameraObject = new GameObject("Main Camera");
            cameraObject.tag = "MainCamera";
            cameraObject.AddComponent<Camera>();
            var check = cameraObject.AddComponent<ReconEnvironmentCheck>();
            check.splatRenderer = splatRenderer;
            check.ground = groundObject.transform;
            check.groundProxy = groundProxy;
            check.probe = probe;
            check.probeRadius = probeRadius;
            check.groundTopY = groundTopY;
            check.expectedRestY = groundTopY + probeRadius;
            check.upAxis = up;
            check.angleToDeclaredDeg = alignment.angle_to_declared_deg;

            // 代理メッシュとプローブをスクリーンショットで見やすくするための光源。
            // 周回撮影には影響させないため消灯しておき、プローブ確認の撮影時に ReconEnvironmentCheck が点ける。
            var lightObject = new GameObject("VerificationLight");
            lightObject.transform.rotation = Quaternion.Euler(50f, -30f, 0f);
            var verificationLight = lightObject.AddComponent<Light>();
            verificationLight.type = LightType.Directional;
            verificationLight.intensity = 1.0f;
            verificationLight.enabled = false;
            check.verificationLight = verificationLight;

            Directory.CreateDirectory(Path.GetDirectoryName(ScenePath));
            AssetDatabase.Refresh();
            if (!EditorSceneManager.SaveScene(scene, ScenePath))
            {
                Fail("シーンを保存できません: " + ScenePath);
                return;
            }
            Debug.Log($"[Recon] environment scene saved: {ScenePath} groundTopY={groundTopY} " +
                      $"groundTopCenter={topCenter.ToString("F4")} probeRadius={probeRadius} drop={dropHeight}");
        }

        [MenuItem("Robots/Environments/Recon/Build environment Mac player")]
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
