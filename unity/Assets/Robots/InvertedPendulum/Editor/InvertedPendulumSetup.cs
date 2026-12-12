// 現在のシーンへ倒立台車をコードから生成する Editor 補助。
// 生成済みの台車がある場合は置き換えるため、何度実行しても台車は 1 つだけになる。
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.InvertedPendulum.Editor
{
    public static class InvertedPendulumSetup
    {
        [MenuItem("Robots/InvertedPendulum/1. Build robot in current scene")]
        public static void BuildRobot()
        {
            int replaced = RemoveExistingRobots();
            var robot = InvertedPendulumBuilder.Build();
            Undo.RegisterCreatedObjectUndo(robot.gameObject, "Build inverted pendulum robot");
            Selection.activeGameObject = robot.gameObject;
            EditorSceneManager.MarkSceneDirty(robot.gameObject.scene);
            Debug.Log(replaced > 0
                ? $"[InvertedPendulum] robot rebuilt from URDF values (replaced {replaced} existing)"
                : "[InvertedPendulum] robot built from URDF values");
        }

        static int RemoveExistingRobots()
        {
            int removed = 0;
            foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
            {
                if (root.GetComponent<InvertedPendulumRobot>() == null) continue;
                Undo.DestroyObjectImmediate(root);
                removed++;
            }
            return removed;
        }

        [MenuItem("Robots/InvertedPendulum/3. Add ROS bridge to selected robot")]
        public static void AddRosBridge()
        {
            var selected = Selection.activeGameObject;
            var robot = selected != null ? selected.GetComponentInParent<InvertedPendulumRobot>() : null;
            if (robot == null)
            {
                Debug.LogError("[InvertedPendulum] InvertedPendulumRobot を含む GameObject を選択してください");
                return;
            }
            if (robot.GetComponent<InvertedPendulumRosBridge>() == null)
            {
                Undo.AddComponent<InvertedPendulumRosBridge>(robot.gameObject);
                EditorSceneManager.MarkSceneDirty(robot.gameObject.scene);
                Debug.Log("[InvertedPendulum] ROS bridge added");
            }
            else
            {
                Debug.Log("[InvertedPendulum] ROS bridge は既にあります");
            }
        }

        [MenuItem("Robots/InvertedPendulum/2. Validate selected robot")]
        public static void ValidateSelectedRobot()
        {
            var selected = Selection.activeGameObject;
            var robot = selected != null ? selected.GetComponentInParent<InvertedPendulumRobot>() : null;
            if (robot == null)
            {
                Debug.LogError("[InvertedPendulum] InvertedPendulumRobot を含む GameObject を選択してください");
                return;
            }
            if (InvertedPendulumChecks.TryValidate(robot, out string error))
                Debug.Log("[InvertedPendulum] robot validation PASS");
            else
                Debug.LogError("[InvertedPendulum] robot validation FAIL: " + error);
        }
    }
}
