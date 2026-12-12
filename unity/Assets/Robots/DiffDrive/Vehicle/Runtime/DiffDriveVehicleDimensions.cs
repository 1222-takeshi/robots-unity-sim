// diff-drive-robot の URDF (ros2_ws/src/ddr_description/urdf/ddr.urdf.xacro) を
// Unity の座標へ写した寸法定義。ROS: x=前方、y=左、z=上。Unity: x=右、y=上、z=前方。
// 変換は Unity = (-ROS y, ROS z, ROS x) とし、左車輪が Unity の -x 側になるようにする。
using System;
using UnityEngine;

namespace Robots.DiffDrive.Vehicle
{
    [Serializable]
    public struct DiffDriveVehicleDimensions
    {
        [Tooltip("URDF chassis_length [m]")]
        public float chassisLength;
        [Tooltip("URDF chassis_width [m]")]
        public float chassisWidth;
        [Tooltip("URDF chassis_height [m]")]
        public float chassisHeight;
        [Tooltip("URDF wheel_separation [m]。2026-11-29 実測のトレッド")]
        public float wheelSeparation;
        [Tooltip("URDF wheel_diameter [m]。2026-11-29 実測のタイヤ外径")]
        public float wheelDiameter;
        [Tooltip("URDF wheel_width [m]。2026-11-29 実測（左右平均）")]
        public float wheelWidth;
        [Tooltip("URDF caster の球半径 [m]")]
        public float casterRadius;
        [Tooltip("URDF caster_joint の x = chassis_length / 2 - 0.02 [m]")]
        public float casterForwardInset;
        [Tooltip("URDF imu_joint の origin xyz [m] (ROS 座標)")]
        public Vector3 imuOffsetRos;
        [Tooltip("URDF laser_joint の origin xyz [m] (ROS 座標)")]
        public Vector3 laserOffsetRos;

        public static DiffDriveVehicleDimensions UrdfDefaults => new DiffDriveVehicleDimensions
        {
            chassisLength = 0.20f,
            chassisWidth = 0.15f,
            chassisHeight = 0.04f,
            wheelSeparation = 0.12873f,
            wheelDiameter = 0.067183f,
            wheelWidth = 0.024567f,
            casterRadius = 0.015f,
            casterForwardInset = 0.02f,
            imuOffsetRos = Vector3.zero,
            laserOffsetRos = new Vector3(0.05f, 0f, 0.05f),
        };

        public float WheelRadius => wheelDiameter * 0.5f;

        /// <summary>Unity の車体寸法 (幅, 高さ, 長さ)。</summary>
        public Vector3 ChassisSizeUnity => new Vector3(chassisWidth, chassisHeight, chassisLength);

        public Vector3 LeftWheelPosition => new Vector3(-wheelSeparation * 0.5f, 0f, 0f);
        public Vector3 RightWheelPosition => new Vector3(wheelSeparation * 0.5f, 0f, 0f);

        /// <summary>URDF の caster_joint。z 成分は車輪半径とキャスター半径から決まる。</summary>
        public Vector3 CasterPosition => new Vector3(
            0f,
            -(WheelRadius - casterRadius),
            chassisLength * 0.5f - casterForwardInset);

        public Vector3 BaseFootprintPosition => new Vector3(0f, -WheelRadius, 0f);
        public Vector3 ImuPosition => RosToUnity(imuOffsetRos);
        public Vector3 LaserPosition => RosToUnity(laserOffsetRos);

        public static Vector3 RosToUnity(Vector3 ros)
        {
            return new Vector3(-ros.y, ros.z, ros.x);
        }

        public bool TryValidate(out string error)
        {
            if (!IsPositiveFinite(chassisLength)) { error = "chassisLength は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(chassisWidth)) { error = "chassisWidth は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(chassisHeight)) { error = "chassisHeight は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(wheelSeparation)) { error = "wheelSeparation は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(wheelDiameter)) { error = "wheelDiameter は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(wheelWidth)) { error = "wheelWidth は正の有限値が必要です"; return false; }
            if (!IsPositiveFinite(casterRadius)) { error = "casterRadius は正の有限値が必要です"; return false; }
            if (casterRadius > WheelRadius) { error = "casterRadius が wheelRadius より大きいため、URDF のキャスター位置を再現できません"; return false; }
            if (!IsFinite(casterForwardInset)) { error = "casterForwardInset は有限値が必要です"; return false; }
            if (!IsFinite(imuOffsetRos)) { error = "imuOffsetRos は有限値が必要です"; return false; }
            if (!IsFinite(laserOffsetRos)) { error = "laserOffsetRos は有限値が必要です"; return false; }
            error = null;
            return true;
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }

        static bool IsFinite(Vector3 value)
        {
            return IsFinite(value.x) && IsFinite(value.y) && IsFinite(value.z);
        }

        static bool IsPositiveFinite(float value)
        {
            return IsFinite(value) && value > 0f;
        }
    }
}
