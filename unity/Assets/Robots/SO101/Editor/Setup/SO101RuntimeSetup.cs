// 取り込んだ Prefab に、ROS とつなぐための部品を付ける（一度きりの作業。何度実行しても同じ結果）。
//   メニュー: Robots/SO101/3. Add runtime components to prefab
//   batchmode: Unity -batchmode -quit -projectPath unity -executeMethod Robots.SO101.Editor.Setup.SO101RuntimeSetup.AddRuntimeComponents
// やること:
//   1. Config/SO101DriveConfig.asset が無ければ既定値で作る（あれば触らない）
//   2. Prefab のルートに SO101Arm・SO101JointCommandSubscriber・SO101JointStatePublisher・SO101ProfileLoader が無ければ付ける（あれば設定を変えない）
//   3. SO101Arm.driveConfig が空なら 1 の asset を入れる
//   4. URDF Importer の Controller・FKRobot・JointControl を外す（Start でドライブの値を上書きし、キーボード操作と競合するため）
//   5. SO101JointCommandSubscriber.timeoutBehavior を KeepLastTarget にする（アームは指令が途切れても最後の目標を保つ）。
//      Prefab の値が既定値（Hold）のときだけ書き換える。意図して別の値にしてあれば触らない（SO101TimeoutPolicy.Decide）。
//      Hold を意図して選んだときは、SO101JointCommandSubscriber.timeoutBehaviorExplicit を true にしておく（何度実行しても書き換わらない）。
//      開いているシーンのうち、Prefab のインスタンスで値を上書きしているもの、timeoutBehaviorExplicit が true のものは触らない。
// Prefab が無いときは何もしないで終わる（終了コード 1）。
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.SO101.Editor.Setup
{
    public static class SO101RuntimeSetup
    {
        public const string PrefabPath = "Assets/Robots/SO101/Prefabs/so101_new_calib.prefab";
        public const string ConfigPath = "Assets/Robots/SO101/Config/SO101DriveConfig.asset";
        const SO101TimeoutBehavior ArmTimeoutBehavior = SO101TimeoutPolicy.ArmSetupValue;

        [MenuItem("Robots/SO101/3. Add runtime components to prefab")]
        public static void AddRuntimeComponents()
        {
            int rc = Run();
            if (Application.isBatchMode) EditorApplication.Exit(rc);
        }

        static int Run()
        {
            if (!File.Exists(PrefabPath))
            {
                Debug.LogError($"[SO101] Prefab がありません: {PrefabPath}（先に取り込みを済ませる）");
                return 1;
            }
            var config = AssetDatabase.LoadAssetAtPath<SO101DriveConfig>(ConfigPath);
            if (config == null)
            {
                Directory.CreateDirectory(Path.GetDirectoryName(ConfigPath));
                config = ScriptableObject.CreateInstance<SO101DriveConfig>();
                AssetDatabase.CreateAsset(config, ConfigPath);
                AssetDatabase.SaveAssets();
                Debug.Log($"[SO101] 作成: {ConfigPath}");
            }

            var root = PrefabUtility.LoadPrefabContents(PrefabPath);
            int changed = 0;
            try
            {
                var arm = root.GetComponent<SO101Arm>();
                if (arm == null) { arm = root.AddComponent<SO101Arm>(); changed++; Debug.Log("[SO101] 追加: SO101Arm"); }
                if (arm.driveConfig == null) { arm.driveConfig = config; changed++; Debug.Log("[SO101] 設定: SO101Arm.driveConfig"); }
                var sub = root.GetComponent<SO101JointCommandSubscriber>();
                if (sub == null) { sub = root.AddComponent<SO101JointCommandSubscriber>(); changed++; Debug.Log("[SO101] 追加: SO101JointCommandSubscriber"); }
                switch (SO101TimeoutPolicy.Decide(sub.timeoutBehavior, SO101TimeoutPolicy.IsExplicit(sub.timeoutBehaviorExplicit, false), false))
                {
                    case SO101SetupAction.Overwrite: sub.timeoutBehavior = ArmTimeoutBehavior; changed++; Debug.Log($"[SO101] 設定: timeoutBehavior = {ArmTimeoutBehavior}"); break;
                    case SO101SetupAction.KeepExplicit: Debug.Log($"[SO101] timeoutBehavior = {sub.timeoutBehavior}（意図した設定として残します）"); break;
                }
                if (root.GetComponent<SO101JointStatePublisher>() == null) { root.AddComponent<SO101JointStatePublisher>(); changed++; Debug.Log("[SO101] 追加: SO101JointStatePublisher"); }
                if (root.GetComponent<SO101ProfileLoader>() == null) { root.AddComponent<SO101ProfileLoader>(); changed++; Debug.Log("[SO101] 追加: SO101ProfileLoader"); }
                changed += RemoveImporterControl(root);

                if (changed > 0)
                {
                    PrefabUtility.SaveAsPrefabAsset(root, PrefabPath);
                    Debug.Log($"[SO101] {changed} 件を変えて保存しました: {PrefabPath}");
                }
                else Debug.Log("[SO101] 変更なし（すでに設定済み）");
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
            SetTimeoutBehaviorInOpenScenes();
            return 0;
        }

        static void SetTimeoutBehaviorInOpenScenes()
        {
            int n = 0;
            foreach (var sub in Object.FindObjectsByType<SO101JointCommandSubscriber>(FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                // Prefab のインスタンスで timeoutBehavior を上書きしているシーン上の設定は、意図した値として残す
                bool overridden = PrefabUtility.IsPartOfPrefabInstance(sub) && IsOverridden(sub);
                if (SO101TimeoutPolicy.Decide(sub.timeoutBehavior, SO101TimeoutPolicy.IsExplicit(sub.timeoutBehaviorExplicit, overridden), false) != SO101SetupAction.Overwrite) continue;
                sub.timeoutBehavior = ArmTimeoutBehavior;
                EditorSceneManager.MarkSceneDirty(sub.gameObject.scene);
                n++;
            }
            if (n == 0) return;
            Debug.Log($"[SO101] シーンの {n} 個の timeoutBehavior を {ArmTimeoutBehavior} にしました");
            if (Application.isBatchMode) EditorSceneManager.SaveOpenScenes();
        }

        static bool IsOverridden(SO101JointCommandSubscriber sub)
        {
            foreach (var m in PrefabUtility.GetPropertyModifications(sub) ?? new PropertyModification[0])
                if (m.target == PrefabUtility.GetCorrespondingObjectFromSource(sub) && m.propertyPath == nameof(SO101JointCommandSubscriber.timeoutBehavior)) return true;
            return false;
        }

        static int RemoveImporterControl(GameObject root)
        {
            int n = 0;
#if SO101_URDF_IMPORTER
            foreach (var c in root.GetComponentsInChildren<JointControl>(true)) { Object.DestroyImmediate(c, true); n++; }
            foreach (var c in root.GetComponentsInChildren<Unity.Robotics.UrdfImporter.Control.FKRobot>(true)) { Object.DestroyImmediate(c, true); n++; }
            foreach (var c in root.GetComponentsInChildren<Unity.Robotics.UrdfImporter.Control.Controller>(true)) { Object.DestroyImmediate(c, true); n++; }
            if (n > 0) Debug.Log($"[SO101] URDF Importer の操作用コンポーネントを {n} 個外しました");
#endif
            return n;
        }
    }
}
