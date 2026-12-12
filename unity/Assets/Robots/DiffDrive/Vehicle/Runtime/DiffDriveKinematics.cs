// 差動2輪の運動計算。車輪の回転と車体の移動を分けるため、UnityEngine の
// Transform を触らず、速度変換と平面上の積分だけをここに置く。
using System;
using UnityEngine;

namespace Robots.DiffDrive.Vehicle
{
    public static class DiffDriveKinematics
    {
        public static float SurfaceSpeed(float angularVelocityRadPerSec, float wheelRadius)
        {
            RequireFinite(angularVelocityRadPerSec, nameof(angularVelocityRadPerSec));
            RequirePositiveFinite(wheelRadius, nameof(wheelRadius));
            return angularVelocityRadPerSec * wheelRadius;
        }

        public static float AngularVelocity(float surfaceSpeedMetersPerSec, float wheelRadius)
        {
            RequireFinite(surfaceSpeedMetersPerSec, nameof(surfaceSpeedMetersPerSec));
            RequirePositiveFinite(wheelRadius, nameof(wheelRadius));
            return surfaceSpeedMetersPerSec / wheelRadius;
        }

        /// <summary>
        /// 左右車輪の接地点速度から、Unity の前進速度と yaw 角速度を返す。
        /// 右車輪が速いと車体は左へ曲がるため、Unity の yaw (右方向が正) は
        /// (左速度 - 右速度) / トレッド になる。
        /// </summary>
        public static void BodyVelocity(
            float leftSurfaceSpeed,
            float rightSurfaceSpeed,
            float wheelSeparation,
            out float forwardSpeed,
            out float unityYawRateRadPerSec)
        {
            RequireFinite(leftSurfaceSpeed, nameof(leftSurfaceSpeed));
            RequireFinite(rightSurfaceSpeed, nameof(rightSurfaceSpeed));
            RequirePositiveFinite(wheelSeparation, nameof(wheelSeparation));
            forwardSpeed = (leftSurfaceSpeed + rightSurfaceSpeed) * 0.5f;
            unityYawRateRadPerSec = (leftSurfaceSpeed - rightSurfaceSpeed) / wheelSeparation;
        }

        /// <summary>Unity の平面 (x=右、z=前方) 上で pose を dt 秒ぶん進める。</summary>
        public static void Integrate(
            ref Vector3 position,
            ref float yawRad,
            float leftSurfaceSpeed,
            float rightSurfaceSpeed,
            float wheelSeparation,
            float deltaTime)
        {
            RequireFinite(deltaTime, nameof(deltaTime));
            if (deltaTime < 0f) throw new ArgumentOutOfRangeException(nameof(deltaTime), "deltaTime は 0 以上が必要です");
            if (deltaTime == 0f) return;

            BodyVelocity(leftSurfaceSpeed, rightSurfaceSpeed, wheelSeparation,
                out float forwardSpeed, out float yawRate);
            float startYaw = yawRad;
            float endYaw = yawRad + yawRate * deltaTime;

            if (Mathf.Abs(yawRate) < 1e-7f)
            {
                position += ForwardFromYaw(startYaw) * (forwardSpeed * deltaTime);
            }
            else
            {
                float travelRadius = forwardSpeed / yawRate;
                position.x += travelRadius * (Mathf.Cos(startYaw) - Mathf.Cos(endYaw));
                position.z += travelRadius * (Mathf.Sin(endYaw) - Mathf.Sin(startYaw));
            }
            yawRad = NormalizeAngle(endYaw);
        }

        public static Vector3 ForwardFromYaw(float yawRad)
        {
            return new Vector3(Mathf.Sin(yawRad), 0f, Mathf.Cos(yawRad));
        }

        public static float NormalizeAngle(float angleRad)
        {
            RequireFinite(angleRad, nameof(angleRad));
            return Mathf.Repeat(angleRad + Mathf.PI, Mathf.PI * 2f) - Mathf.PI;
        }

        internal static void RequireFinite(float value, string name)
        {
            if (float.IsNaN(value) || float.IsInfinity(value))
                throw new ArgumentOutOfRangeException(name, "有限値が必要です");
        }

        internal static void RequirePositiveFinite(float value, string name)
        {
            RequireFinite(value, name);
            if (value <= 0f) throw new ArgumentOutOfRangeException(name, "正の有限値が必要です");
        }
    }
}
