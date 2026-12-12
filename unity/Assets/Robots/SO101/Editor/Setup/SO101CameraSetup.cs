// SO101_Import シーンの Main Camera を、アームの可動範囲（端点と 0 姿勢で採った点）が画面に収まる位置へ寄せる（何度実行しても同じ結果）。
//   メニュー: Robots/SO101/5. Frame main camera on arm
//   batchmode: Unity -batchmode -quit -projectPath unity -executeMethod Robots.SO101.Editor.Setup.SO101CameraSetup.Apply
//   撮影:      Unity -batchmode -quit -projectPath unity -executeMethod Robots.SO101.Editor.Setup.SO101CameraSetup.Capture -camShotOut <png> [-camShotW 1920 -camShotH 1080]
// 範囲の求め方:
//   関節表の下限・上限（SO101JointMath）の端と 0 の姿勢を総当たりで取り、各姿勢の Renderer の bounds を合成する（Edit モードで Transform を回す。終わったら元に戻す）。
//   各姿勢で Renderer の局所 bounds の 8 隅（ワールド座標、2 mm に丸めて重複を除く）を点群として集める。
//   回転の符号は ArticulationBody の規約に依らないよう ±両側を取る（少し広めになる）。
// カメラ: 視線を固定（Yaw/Pitch）し、点群の投影が画面の縦横どちらか大きい方で TargetFill になる距離を二分法で求め、投影の中心がずれる分は注視点で直す。
//   FOV・near は固定値。拡大縮小・RenderTexture の引き伸ばしは使わない。
using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.SO101.Editor.Setup
{
    public static class SO101CameraSetup
    {
        public const string ScenePath = "Assets/Robots/SO101/Scenes/SO101_Import.unity";
        public const float Fov = 50f;            // 縦 FOV（度）。40〜60°
        public const float NearClip = 0.01f;
        public const float FarClip = 20f;        // near が小さいので、深度精度が落ちないように絞る
        public const float TargetFill = 0.80f;   // 可動範囲が画面の縦横どちらか大きい方に占める割合（0.6〜0.8）
        public const float Yaw = 35f;            // 正面（-Z 側）から横へ振る角度
        public const float Pitch = 20f;          // 見下ろす角度
        public const float AspectW = 16f, AspectH = 9f;

        [MenuItem("Robots/SO101/5. Frame main camera on arm")]
        public static void Apply()
        {
            int rc;
            try { rc = Run(); }
            catch (Exception e) { Debug.LogError("[SO101] camera: " + e); rc = 1; }
            if (Application.isBatchMode) EditorApplication.Exit(rc);
        }

        static int Run()
        {
            // 対話実行では、開いているシーンの未保存の編集を確かめてから置き換える（キャンセルなら何もしない）
            if (!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
            {
                Debug.Log("[SO101] camera: キャンセルされたため、シーンを置き換えずに中止しました");
                return 0;
            }
            var scene = EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            var cam = FindMainCamera();
            var arm = UnityEngine.Object.FindFirstObjectByType<SO101Arm>();
            if (cam == null || arm == null) { Debug.LogError("[SO101] camera: Main Camera か SO101Arm がシーンにありません"); return 1; }

            var pts = ReachPoints(arm);
            var b = new Bounds(pts[0], Vector3.zero);
            foreach (var p in pts) b.Encapsulate(p);
            Debug.Log($"[SO101] 可動範囲: {pts.Count} 点, AABB center={b.center:F4} size={b.size:F4}");
            Frame(pts, Fov, AspectW / AspectH, out Vector3 pos, out Quaternion rot, out float dist);

            cam.transform.SetPositionAndRotation(pos, rot);
            cam.orthographic = false;
            cam.fieldOfView = Fov;
            cam.nearClipPlane = NearClip;
            cam.farClipPlane = FarClip;
            EditorUtility.SetDirty(cam);
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log($"[SO101] Main Camera: pos={pos:F4} euler={rot.eulerAngles:F2} fov={Fov} near={NearClip} far={FarClip} distance={dist:F3} m（fill {TargetFill:P0}）");
            return 0;
        }

        static Camera FindMainCamera()
        {
            foreach (var c in UnityEngine.Object.FindObjectsByType<Camera>(FindObjectsSortMode.None))
                if (c.CompareTag("MainCamera")) return c;
            return null;
        }

        /// <summary>全関節の端の姿勢を総当たりして、Renderer の局所 bounds の 8 隅を集める。</summary>
        public static List<Vector3> ReachPoints(SO101Arm arm)
        {
            var map = SO101JointMap.Build(arm.transform, arm.driveConfig);
            if (!map.Complete) throw new InvalidOperationException("関節が見つかりません: " + string.Join(", ", map.missing));
            var renderers = arm.GetComponentsInChildren<Renderer>(false);
            var saved = new List<(Transform t, Vector3 p, Quaternion r)>();
            foreach (var ab in map.bodies) saved.Add((ab.transform, ab.transform.localPosition, ab.transform.localRotation));

            var seen = new HashSet<Vector3Int>(); var pts = new List<Vector3>();
            void Grow()
            {
                foreach (var r in renderers)
                {
                    if (!r.enabled) continue;
                    Bounds lb = r.localBounds;
                    for (int i = 0; i < 8; i++)
                    {
                        Vector3 w = r.transform.TransformPoint(lb.center + Vector3.Scale(lb.extents, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1)));
                        if (seen.Add(Vector3Int.RoundToInt(w * 500f))) pts.Add(w);
                    }
                }
            }
            void Walk(int i)
            {
                if (i == map.bodies.Length) { Grow(); return; }
                var ab = map.bodies[i];
                var angles = new SortedSet<float> { 0f };
                float lo = SO101JointMath.RadToDeg(SO101JointMath.LowerRad[i]), hi = SO101JointMath.RadToDeg(SO101JointMath.UpperRad[i]);
                foreach (var a in new[] { lo, hi, -lo, -hi }) angles.Add(a);
                var t = ab.transform; var p0 = t.localPosition; var r0 = t.localRotation;
                foreach (float a in angles)
                {
                    t.localPosition = p0; t.localRotation = r0;
                    Vector3 pivot = t.TransformPoint(ab.anchorPosition);
                    Vector3 axis = t.TransformDirection(ab.anchorRotation * Vector3.right);
                    t.RotateAround(pivot, axis, a);
                    Walk(i + 1);
                }
                t.localPosition = p0; t.localRotation = r0;
            }
            try { Walk(0); }
            finally { foreach (var s in saved) s.t.SetLocalPositionAndRotation(s.p, s.r); }
            if (pts.Count == 0) throw new InvalidOperationException("Renderer がありません");
            return pts;
        }

        /// <summary>点群 pts が画面の TargetFill になるカメラ位置・向きを返す。</summary>
        public static void Frame(List<Vector3> pts, float fovDeg, float aspect, out Vector3 pos, out Quaternion rot, out float dist)
        {
            rot = Quaternion.Euler(Pitch, -Yaw, 0f);   // -Z 側から見る。+X 側へ回り込む
            Vector3 fwd = rot * Vector3.forward, right = rot * Vector3.right, up = rot * Vector3.up;
            float tanV = Mathf.Tan(fovDeg * 0.5f * Mathf.Deg2Rad), tanH = tanV * aspect;
            var b = new Bounds(pts[0], Vector3.zero);
            foreach (var p in pts) b.Encapsulate(p);

            // 投影した点群の NDC の範囲。カメラの後ろに点があれば false
            bool Project(Vector3 target, float d, out float xmin, out float xmax, out float ymin, out float ymax)
            {
                xmin = ymin = float.MaxValue; xmax = ymax = float.MinValue;
                foreach (var c in pts)
                {
                    Vector3 v = c - (target - fwd * d);
                    float z = Vector3.Dot(v, fwd);
                    if (z <= 1e-4f) return false;
                    float x = Vector3.Dot(v, right) / (z * tanH), y = Vector3.Dot(v, up) / (z * tanV);
                    xmin = Mathf.Min(xmin, x); xmax = Mathf.Max(xmax, x); ymin = Mathf.Min(ymin, y); ymax = Mathf.Max(ymax, y);
                }
                return true;
            }

            Vector3 tgt = b.center; dist = 1f;
            for (int iter = 0; iter < 8; iter++)
            {
                float lo = b.extents.magnitude * 0.5f, hi = b.extents.magnitude * 50f;
                for (int k = 0; k < 60; k++)
                {
                    float mid = 0.5f * (lo + hi);
                    bool ok = Project(tgt, mid, out float x0, out float x1, out float y0, out float y1);
                    float fill = ok ? Mathf.Max(x1 - x0, y1 - y0) * 0.5f : float.MaxValue;
                    if (fill > TargetFill) lo = mid; else hi = mid;
                }
                dist = hi;
                Project(tgt, dist, out float xa, out float xb, out float ya, out float yb);
                tgt += right * (0.5f * (xa + xb) * tanH * dist) + up * (0.5f * (ya + yb) * tanV * dist);   // 投影の中心ずれを注視点で直す
            }
            pos = tgt - fwd * dist;
        }

        /// <summary>Main Camera から PNG を撮る。RenderTexture は出力サイズそのまま（引き伸ばさない）。</summary>
        public static void Capture()
        {
            int rc;
            try { rc = CaptureRun(); }
            catch (Exception e) { Debug.LogError("[SO101] capture: " + e); rc = 1; }
            if (Application.isBatchMode) EditorApplication.Exit(rc);
        }

        static string Arg(string name, string def)
        {
            var a = Environment.GetCommandLineArgs();
            for (int i = 0; i < a.Length - 1; i++) if (a[i] == name) return a[i + 1];
            return def;
        }

        static int CaptureRun()
        {
            string outPath = Arg("-camShotOut", null);
            if (string.IsNullOrEmpty(outPath)) { Debug.LogError("[SO101] -camShotOut <png> が必要です"); return 1; }
            int w = int.Parse(Arg("-camShotW", "1920")), h = int.Parse(Arg("-camShotH", "1080"));
            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            var cam = FindMainCamera();
            if (cam == null) { Debug.LogError("[SO101] Main Camera がありません"); return 1; }

            var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB) { antiAliasing = 8 };
            var prevTarget = cam.targetTexture; var prevActive = RenderTexture.active;
            try
            {
                cam.targetTexture = rt;
                cam.Render();
                RenderTexture.active = rt;
                var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
                tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
                tex.Apply();
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outPath)));
                File.WriteAllBytes(outPath, tex.EncodeToPNG());
                UnityEngine.Object.DestroyImmediate(tex);
            }
            finally { cam.targetTexture = prevTarget; RenderTexture.active = prevActive; rt.Release(); UnityEngine.Object.DestroyImmediate(rt); }
            Debug.Log($"[SO101] 撮影: {outPath} ({w}x{h}) cam pos={cam.transform.position:F3} fov={cam.fieldOfView} near={cam.nearClipPlane}");
            return 0;
        }
    }
}
