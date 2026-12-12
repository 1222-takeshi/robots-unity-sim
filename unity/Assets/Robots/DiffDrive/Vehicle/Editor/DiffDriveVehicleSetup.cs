// 現在のシーンへ URDF 相当の車体をコードから生成する Editor 補助。
// シーンを直接編集して保存する代わりに、必要なときに同じ階層を作り直せる。
// 生成済みの車体がある場合は置き換えるため、何度実行しても車体は1つだけになる。
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Robots.DiffDrive.Vehicle.Editor
{
    public static class DiffDriveVehicleSetup
    {
        [MenuItem("Robots/DiffDrive/Vehicle/1. Build vehicle in current scene")]
        public static void BuildVehicle()
        {
            int replaced = RemoveExistingVehicles();
            var vehicle = DiffDriveVehicleBuilder.Build(DiffDriveVehicleDimensions.UrdfDefaults);
            Undo.RegisterCreatedObjectUndo(vehicle.gameObject, "Build DiffDrive vehicle");
            Selection.activeGameObject = vehicle.gameObject;
            EditorSceneManager.MarkSceneDirty(vehicle.gameObject.scene);
            Debug.Log(replaced > 0
                ? $"[DiffDrive] vehicle rebuilt from URDF dimensions (replaced {replaced} existing)"
                : "[DiffDrive] vehicle built from URDF dimensions");
        }

        /// <summary>
        /// 現在のシーンのルートにある生成済み車体をすべて外し、外した数を返す。
        /// 生成結果はコードから作り直せるため既存分は残さず置き換え、
        /// メニューを何度実行しても車体が重複しないようにする。
        /// </summary>
        static int RemoveExistingVehicles()
        {
            int removed = 0;
            foreach (var root in EditorSceneManager.GetActiveScene().GetRootGameObjects())
            {
                if (root.GetComponent<DiffDriveVehicle>() == null) continue;
                Undo.DestroyObjectImmediate(root);
                removed++;
            }
            return removed;
        }

        [MenuItem("Robots/DiffDrive/Vehicle/2. Validate selected vehicle")]
        public static void ValidateSelectedVehicle()
        {
            var selected = Selection.activeGameObject;
            var vehicle = selected != null ? selected.GetComponentInParent<DiffDriveVehicle>() : null;
            if (vehicle == null)
            {
                Debug.LogError("[DiffDrive] DiffDriveVehicle を含む GameObject を選択してください");
                return;
            }
            if (DiffDriveVehicleChecks.TryValidate(vehicle, out string error))
                Debug.Log("[DiffDrive] vehicle validation PASS");
            else
                Debug.LogError("[DiffDrive] vehicle validation FAIL: " + error);
        }
    }
}
