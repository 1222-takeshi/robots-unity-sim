// 差動2輪車体のルート (base_link)。左右車輪の回転は DiffDriveWheel、
// 車体の平面移動は DiffDriveKinematics に分け、通信や仮想Picoの都合を
// このコンポーネントへ持ち込まない。
using UnityEngine;

namespace Robots.DiffDrive.Vehicle
{
    public sealed class DiffDriveVehicle : MonoBehaviour
    {
        public DiffDriveVehicleDimensions dimensions = DiffDriveVehicleDimensions.UrdfDefaults;
        public DiffDriveWheel leftWheel;
        public DiffDriveWheel rightWheel;
        public Transform baseFootprint;
        public Transform imuLink;
        public Transform laserFrame;

        public float YawRad { get; private set; }
        public float LeftSurfaceSpeed => leftWheel != null ? leftWheel.SurfaceSpeed : 0f;
        public float RightSurfaceSpeed => rightWheel != null ? rightWheel.SurfaceSpeed : 0f;

        public float ForwardSpeed
        {
            get
            {
                DiffDriveKinematics.BodyVelocity(LeftSurfaceSpeed, RightSurfaceSpeed,
                    dimensions.wheelSeparation, out float forward, out _);
                return forward;
            }
        }

        public float UnityYawRateRadPerSec
        {
            get
            {
                DiffDriveKinematics.BodyVelocity(LeftSurfaceSpeed, RightSurfaceSpeed,
                    dimensions.wheelSeparation, out _, out float yawRate);
                return yawRate;
            }
        }

        void Awake()
        {
            SyncYawFromTransform();
        }

        public void Configure(
            DiffDriveVehicleDimensions vehicleDimensions,
            DiffDriveWheel left,
            DiffDriveWheel right,
            Transform footprint,
            Transform imu,
            Transform laser)
        {
            dimensions = vehicleDimensions;
            leftWheel = left;
            rightWheel = right;
            baseFootprint = footprint;
            imuLink = imu;
            laserFrame = laser;
            SyncYawFromTransform();
        }

        /// <summary>仮想Picoや上位の駆動アダプタが使う入口。単位は rad/s。</summary>
        public void SetWheelAngularVelocity(float leftRadPerSec, float rightRadPerSec)
        {
            RequireWheels();
            leftWheel.SetAngularVelocity(leftRadPerSec);
            rightWheel.SetAngularVelocity(rightRadPerSec);
        }

        /// <summary>仮想Picoや上位の駆動アダプタが使う入口。単位は m/s。</summary>
        public void SetWheelSurfaceSpeed(float leftMetersPerSec, float rightMetersPerSec)
        {
            RequireWheels();
            leftWheel.SetSurfaceSpeed(leftMetersPerSec);
            rightWheel.SetSurfaceSpeed(rightMetersPerSec);
        }

        public void Stop()
        {
            if (leftWheel != null) leftWheel.SetAngularVelocity(0f);
            if (rightWheel != null) rightWheel.SetAngularVelocity(0f);
        }

        public void ResetMotionState()
        {
            Stop();
            if (leftWheel != null) leftWheel.ResetRotation();
            if (rightWheel != null) rightWheel.ResetRotation();
            SyncYawFromTransform();
        }

        void FixedUpdate()
        {
            Advance(Time.fixedDeltaTime);
        }

        public void Advance(float deltaTime)
        {
            if (leftWheel == null || rightWheel == null) return;

            // 車輪の応答（モーターモデルの一次遅れ）を先に進め、同じステップの
            // 実際の接地点速度で車体を進める。既定値（理想）では速度は変わらない。
            leftWheel.Advance(deltaTime);
            rightWheel.Advance(deltaTime);
            float leftSpeed = leftWheel.SurfaceSpeed;
            float rightSpeed = rightWheel.SurfaceSpeed;

            Vector3 position = transform.localPosition;
            float yaw = YawRad;
            DiffDriveKinematics.Integrate(ref position, ref yaw,
                leftSpeed, rightSpeed, dimensions.wheelSeparation, deltaTime);
            transform.localPosition = position;
            YawRad = yaw;
            transform.localRotation = Quaternion.Euler(0f, yaw * Mathf.Rad2Deg, 0f);
        }

        void SyncYawFromTransform()
        {
            YawRad = DiffDriveKinematics.NormalizeAngle(transform.localEulerAngles.y * Mathf.Deg2Rad);
        }

        void RequireWheels()
        {
            if (leftWheel == null || rightWheel == null)
                throw new System.InvalidOperationException("左右の DiffDriveWheel が設定されていません");
        }
    }
}
