// 現在のシーンへ最小の室内コースをコードから生成する Editor 補助。
// 部屋の寸法は DiffDriveRoomDimensions.BuilderDefaults を使うため、
// 寸法を変える場合は既定値を変更してから再生成する。
// 生成済みの部屋がある場合は置き換えるため、何度実行しても部屋は1つだけになる。
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.DiffDrive.Room.Editor
{
    public static class DiffDriveRoomSetup
    {
        [MenuItem("Robots/DiffDrive/Room/1. Build room in current scene")]
        public static void BuildRoom()
        {
            int replaced = RemoveExistingRooms();
            var room = DiffDriveRoomBuilder.Build(DiffDriveRoomDimensions.BuilderDefaults);
            Undo.RegisterCreatedObjectUndo(room.gameObject, "Build DiffDrive room");
            Selection.activeGameObject = room.gameObject;
            EditorSceneManager.MarkSceneDirty(room.gameObject.scene);
            Debug.Log(replaced > 0
                ? $"[DiffDrive] room rebuilt from builder dimensions (replaced {replaced} existing)"
                : "[DiffDrive] room built from builder dimensions");
        }

        /// <summary>
        /// 現在のシーンのルートにある生成済みの部屋をすべて外し、外した数を返す。
        /// 生成結果はコードから作り直せるため既存分は残さず置き換え、
        /// メニューを何度実行しても部屋が重複しないようにする。
        /// </summary>
        static int RemoveExistingRooms()
        {
            int removed = 0;
            foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
            {
                if (root.GetComponent<DiffDriveRoom>() == null) continue;
                Undo.DestroyObjectImmediate(root);
                removed++;
            }
            return removed;
        }

        [MenuItem("Robots/DiffDrive/Room/2. Validate selected room")]
        public static void ValidateSelectedRoom()
        {
            var selected = Selection.activeGameObject;
            var room = selected != null ? selected.GetComponentInParent<DiffDriveRoom>() : null;
            if (room == null)
            {
                Debug.LogError("[DiffDrive] DiffDriveRoom を含む GameObject を選択してください");
                return;
            }
            if (DiffDriveRoomChecks.TryValidate(room, out string error))
                Debug.Log("[DiffDrive] room validation PASS");
            else
                Debug.LogError("[DiffDrive] room validation FAIL: " + error);
        }
    }
}
