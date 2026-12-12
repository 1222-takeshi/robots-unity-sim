// 統合シーンの生成：DiffDrive シーンを開き、SO-101 を車両デッキ後部へ
// 載せ、WheelDuckPropsBuilder でトレイ・ゾーン・対象物を置いて、
// 別名シーンとして保存し、構成確認用の PNG を描く。
// 元の DiffDrive シーンは書き換えない。土台シーンを毎回開き直すため、
// 何度実行しても生成結果は同じになる。
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.WheelDuck.Editor
{
    public static class WheelDuckSceneSetup
    {
        const string BaseScenePath = "Assets/Robots/DiffDrive/Scenes/DiffDrive.unity";
        const string ArmPrefabPath = "Assets/Robots/SO101/Prefabs/so101_new_calib.prefab";
        const string OutScenePath = "Assets/Scenes/WheelDuck/WheelDuck_Integrated.unity";
        const string PngFileName = "wheelduck_integrated_scene_2026-12-04.png";

        [MenuItem("Robots/WheelDuck/Build integrated scene")]
        public static void BuildFromMenu()
        {
            BuildIntegratedScene();
        }

        // batchmode 用の入口：成否を終了コードへ反映する。
        public static void BuildBatch()
        {
            bool ok = BuildIntegratedScene();
            EditorApplication.Exit(ok ? 0 : 1);
        }

        public static bool BuildIntegratedScene()
        {
            var scene = EditorSceneManager.OpenScene(BaseScenePath, OpenSceneMode.Single);

            Transform chassis = null;
            foreach (var rootGo in scene.GetRootGameObjects())
            {
                chassis = FindDeep(rootGo.transform, "Chassis");
                if (chassis != null) break;
            }
            if (chassis == null)
            {
                Debug.LogError("[WheelDuck] Chassis not found in base scene: " + BaseScenePath);
                return false;
            }
            // 車両ルート = Chassis の最上位の祖先
            var vehicleRoot = chassis;
            while (vehicleRoot.parent != null) vehicleRoot = vehicleRoot.parent;
            float deckTopY = chassis.position.y + chassis.lossyScale.y * 0.5f;
            Debug.Log($"[WheelDuck] vehicle root = {vehicleRoot.name}, chassis pos={chassis.position} scale={chassis.lossyScale} deckTopY={deckTopY:F4}");

            // --- アームをデッキ後部（-z 側）へ搭載 ---
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(ArmPrefabPath);
            if (prefab == null)
            {
                Debug.LogError("[WheelDuck] arm prefab not found: " + ArmPrefabPath);
                return false;
            }
            var arm = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
            arm.name = WheelDuckLayout.ArmObjectName;
            arm.transform.SetParent(vehicleRoot, false);
            var armWorld = new Vector3(chassis.position.x, deckTopY,
                chassis.position.z + WheelDuckLayout.ArmDeckOffsetZ);
            arm.transform.localPosition = vehicleRoot.InverseTransformPoint(armWorld);
            arm.transform.localRotation = Quaternion.Euler(0f, WheelDuckLayout.ArmYawDegrees, 0f);
            Debug.Log($"[WheelDuck] arm placed world={armWorld} local={arm.transform.localPosition}");

            // --- トレイ・ゾーン・対象物 ---
            WheelDuckPropsBuilder.Build(chassis.position, deckTopY);

            // --- 保存（別名） ---
            if (!AssetDatabase.IsValidFolder("Assets/Scenes/WheelDuck"))
                AssetDatabase.CreateFolder("Assets/Scenes", "WheelDuck");
            EditorSceneManager.SaveScene(scene, OutScenePath);
            Debug.Log("[WheelDuck] scene saved: " + OutScenePath);

            // --- 構成確認 PNG（保存後にカメラを動かすため、保存内容へは影響しない） ---
            CapturePng(new Vector3(chassis.position.x, 0f, chassis.position.z));
            return true;
        }

        static void CapturePng(Vector3 origin)
        {
            var cam = Camera.main;
            if (cam == null)
            {
                Debug.LogError("[WheelDuck] Main Camera not found");
                return;
            }
            string pngPath = ResolvePngPath();
            if (pngPath == null)
            {
                Debug.LogWarning("[WheelDuck] WHEELDUCK_MEDIA_DIR が未設定か存在しないため PNG を省略する");
                return;
            }
            cam.transform.position = origin + new Vector3(0.52f, 0.42f, -0.62f);
            cam.transform.LookAt(origin + new Vector3(-0.05f, 0.04f, 0f));
            RenderToPng(cam, pngPath);
            Debug.Log("[WheelDuck] png saved: " + pngPath);
        }

        // PNG の置き場は環境変数 WHEELDUCK_MEDIA_DIR で指定したフォルダ。
        // 未設定または存在しない環境（CI 等）では null を返して PNG を省略する。
        static string ResolvePngPath()
        {
            string mediaDir = System.Environment.GetEnvironmentVariable("WHEELDUCK_MEDIA_DIR");
            return !string.IsNullOrEmpty(mediaDir) && Directory.Exists(mediaDir)
                ? Path.Combine(mediaDir, PngFileName) : null;
        }

        static Transform FindDeep(Transform root, string name)
        {
            if (root.name == name) return root;
            foreach (Transform c in root)
            {
                var r = FindDeep(c, name);
                if (r != null) return r;
            }
            return null;
        }

        static void RenderToPng(Camera cam, string path)
        {
            var rt = new RenderTexture(1280, 720, 24);
            cam.targetTexture = rt;
            cam.Render();
            RenderTexture.active = rt;
            var tex = new Texture2D(1280, 720, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, 1280, 720), 0, 0);
            tex.Apply();
            cam.targetTexture = null;
            RenderTexture.active = null;
            File.WriteAllBytes(path, tex.EncodeToPNG());
            Object.DestroyImmediate(rt);
            Object.DestroyImmediate(tex);
        }
    }
}
