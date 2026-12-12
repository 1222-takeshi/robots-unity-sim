// 生成した車体のリンク関係と寸法を確認する。Editor の検証メニューと
// EditMode テストから同じ条件を使う。
using UnityEngine;

namespace Robots.DiffDrive.Vehicle
{
    public static class DiffDriveVehicleChecks
    {
        public const float PositionTolerance = 0.0005f;

        public static bool TryValidate(DiffDriveVehicle vehicle, out string error)
        {
            if (vehicle == null) { error = "DiffDriveVehicle がありません"; return false; }
            if (!vehicle.dimensions.TryValidate(out error)) return false;
            if (vehicle.leftWheel == null) { error = "leftWheel が未設定です"; return false; }
            if (vehicle.rightWheel == null) { error = "rightWheel が未設定です"; return false; }
            if (vehicle.leftWheel == vehicle.rightWheel) { error = "左右の車輪が同じコンポーネントです"; return false; }
            if (vehicle.leftWheel.transform.parent != vehicle.transform) { error = "left_wheel が base_link の子ではありません"; return false; }
            if (vehicle.rightWheel.transform.parent != vehicle.transform) { error = "right_wheel が base_link の子ではありません"; return false; }
            if (vehicle.leftWheel.name != DiffDriveVehicleBuilder.LeftWheelName) { error = "左車輪の名前が left_wheel ではありません"; return false; }
            if (vehicle.rightWheel.name != DiffDriveVehicleBuilder.RightWheelName) { error = "右車輪の名前が right_wheel ではありません"; return false; }
            if (!Near(vehicle.leftWheel.transform.localPosition, vehicle.dimensions.LeftWheelPosition)) { error = "left_wheel の位置が URDF と一致しません"; return false; }
            if (!Near(vehicle.rightWheel.transform.localPosition, vehicle.dimensions.RightWheelPosition)) { error = "right_wheel の位置が URDF と一致しません"; return false; }
            float separation = Vector3.Distance(
                vehicle.leftWheel.transform.localPosition,
                vehicle.rightWheel.transform.localPosition);
            if (Mathf.Abs(separation - vehicle.dimensions.wheelSeparation) > PositionTolerance) { error = "車輪中心間距離が wheelSeparation と一致しません"; return false; }
            if (Mathf.Abs(vehicle.leftWheel.wheelRadius - vehicle.dimensions.WheelRadius) > PositionTolerance) { error = "左車輪の半径が寸法定義と一致しません"; return false; }
            if (Mathf.Abs(vehicle.rightWheel.wheelRadius - vehicle.dimensions.WheelRadius) > PositionTolerance) { error = "右車輪の半径が寸法定義と一致しません"; return false; }
            if (!CheckMotorModel(vehicle.leftWheel, "左車輪", out error)) return false;
            if (!CheckMotorModel(vehicle.rightWheel, "右車輪", out error)) return false;
            if (!CheckFrame(vehicle.baseFootprint, vehicle, DiffDriveVehicleBuilder.BaseFootprintName, vehicle.dimensions.BaseFootprintPosition, out error)) return false;
            if (!CheckFrame(vehicle.imuLink, vehicle, DiffDriveVehicleBuilder.ImuLinkName, vehicle.dimensions.ImuPosition, out error)) return false;
            if (!CheckFrame(vehicle.laserFrame, vehicle, DiffDriveVehicleBuilder.LaserFrameName, vehicle.dimensions.LaserPosition, out error)) return false;
            if (vehicle.transform.Find(DiffDriveVehicleBuilder.CasterName) == null) { error = "caster が base_link の子にありません"; return false; }
            error = null;
            return true;
        }

        static bool CheckMotorModel(DiffDriveWheel wheel, string label, out string error)
        {
            if (!IsFinite(wheel.motorGain) || wheel.motorGain <= 0f) { error = label + "の motorGain が正の有限値ではありません"; return false; }
            if (!IsFinite(wheel.motorDeadbandRadPerSec) || wheel.motorDeadbandRadPerSec < 0f) { error = label + "の motorDeadbandRadPerSec が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(wheel.motorTimeConstantSec) || wheel.motorTimeConstantSec < 0f) { error = label + "の motorTimeConstantSec が 0 以上の有限値ではありません"; return false; }
            error = null;
            return true;
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }

        static bool CheckFrame(Transform frame, DiffDriveVehicle vehicle, string expectedName, Vector3 expectedPosition, out string error)
        {
            if (frame == null) { error = expectedName + " が未設定です"; return false; }
            if (frame.parent != vehicle.transform) { error = expectedName + " が base_link の子ではありません"; return false; }
            if (frame.name != expectedName) { error = "フレーム名が " + expectedName + " ではありません"; return false; }
            if (!Near(frame.localPosition, expectedPosition)) { error = expectedName + " の位置が URDF と一致しません"; return false; }
            error = null;
            return true;
        }

        static bool Near(Vector3 actual, Vector3 expected)
        {
            return Vector3.Distance(actual, expected) <= PositionTolerance;
        }
    }
}
