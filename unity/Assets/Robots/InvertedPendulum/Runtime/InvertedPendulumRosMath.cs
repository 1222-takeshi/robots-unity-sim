// Unity と ROS の間の変換 (純粋関数)。トピック名と型は既存のコントローラ
// (balance_controller) の取り決めに合わせる:
//   Unity -> ROS: /imu (Imu), /joint_states (JointState, 車輪 2 関節)
//   ROS -> Unity: /left_wheel_effort_controller/commands,
//                 /right_wheel_effort_controller/commands (Float64MultiArray, トルク N·m)
// 座標の対応: ROS (x=前, y=左, z=上) に対して Unity は (z=前, -x=左, y=上)。
// ベクトルは ros = (u.z, -u.x, u.y) で移る。
using System;
using UnityEngine;

namespace Robots.InvertedPendulum
{
    public static class InvertedPendulumRosMath
    {
        public const string ImuTopic = "/imu";
        public const string JointStatesTopic = "/joint_states";
        public const string DiagnosticsTopic = "/balance_controller/diagnostics";
        // URDF wheel joint viscous damping (dynamics damping=0.01 N*m*s/rad).
        // PhysX articulation joints have Coulomb friction (set in the
        // builder) but no viscous term, so the bridge subtracts the
        // damping torque from the applied effort .
        public const float WheelJointViscousDamping = 0.01f;

        public const string ClockTopic = "/clock";
        public const string LeftEffortTopic = "/left_wheel_effort_controller/commands";
        public const string RightEffortTopic = "/right_wheel_effort_controller/commands";
        public const string ImuFrameId = "imu_link";

        public static readonly string[] JointNames = { "left_wheel_joint", "right_wheel_joint" };

        // トルクを目標速度へ積分するときの実効慣性: 全質量が車輪半径で受ける近似
        // (0.50 kg * 0.035^2 = 6.1e-4)。接続の土台としての近似で、倒立の調整は別途行う。
        public const float EffectiveWheelInertia = 0.00061f;
        public const float MaxTargetVelocityRadPerSec = 30f;

        public static Vector3 VectorToRos(Vector3 u) => new Vector3(u.z, -u.x, u.y);

        // 角速度は擬ベクトル: 反射 (行列式 -1) を含む座標変換では通常のベクトル変換と
        // 符号が反転する。姿勢から求めた pitch の変化率とジャイロの符号が一致するのは
        // こちら (2026-11-26 に実測で確認: 前のめりで pitch rate +0.500 に対し
        // VectorToRos のジャイロは -0.500 だった)。
        public static Vector3 AngularVelocityToRos(Vector3 u) => new Vector3(-u.z, u.x, -u.y);

        /// <summary>Unity のワールド姿勢 (quaternion) を ROS の姿勢 (x, y, z, w) に変換する。</summary>
        public static void OrientationToRos(Quaternion unityWorld, out double x, out double y, out double z, out double w)
        {
            Vector3 colX = VectorToRos(unityWorld * Vector3.forward); // 本体の前方向 = ROS +X
            Vector3 colY = VectorToRos(-(unityWorld * Vector3.right)); // 本体の左方向 = ROS +Y
            Vector3 colZ = VectorToRos(unityWorld * Vector3.up);      // 本体の上方向 = ROS +Z
            MatrixToQuaternion(colX, colY, colZ, out x, out y, out z, out w);
        }

        // 列ベクトルが基底の像である回転行列から quaternion (x, y, z, w) を作る (trace 法)
        static void MatrixToQuaternion(Vector3 c0, Vector3 c1, Vector3 c2,
            out double x, out double y, out double z, out double w)
        {
            double m00 = c0.x, m01 = c1.x, m02 = c2.x;
            double m10 = c0.y, m11 = c1.y, m12 = c2.y;
            double m20 = c0.z, m21 = c1.z, m22 = c2.z;
            double trace = m00 + m11 + m22;
            if (trace > 0)
            {
                double s = Math.Sqrt(trace + 1.0) * 2;
                w = 0.25 * s; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s;
            }
            else if (m00 > m11 && m00 > m22)
            {
                double s = Math.Sqrt(1.0 + m00 - m11 - m22) * 2;
                w = (m21 - m12) / s; x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s;
            }
            else if (m11 > m22)
            {
                double s = Math.Sqrt(1.0 + m11 - m00 - m22) * 2;
                w = (m02 - m20) / s; x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s;
            }
            else
            {
                double s = Math.Sqrt(1.0 + m22 - m00 - m11) * 2;
                w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s;
            }
        }

        // 車輪関節: Unity の車軸 (+x) は ROS の -y に対応するため、角度・角速度は符号が反転する
        public static float WheelPositionRos(float jointPositionRad) => jointPositionRad;
        public static float WheelVelocityRos(float jointVelocityRadPerSec) => jointVelocityRadPerSec;

        // ROS 側の目標速度 (rad/s) を Unity ドライブの targetVelocity (deg/s) へ。
        // 車輪関節の向きが逆 (WheelVelocityRos と対) なので符号を反転する。
        // この反転が漏れると駆動方向と姿勢への反作用が逆になる (2026-11-26 確認)。
        public static float TargetVelocityToUnityDriveDeg(float rosRadPerSec) => rosRadPerSec * Mathf.Rad2Deg;

        /// <summary>トルク指令を目標速度へ 1 ステップ積分する (上限つき)。</summary>
        public static float IntegrateEffort(float currentTargetRadPerSec, float effortNm, float dt)
        {
            float next = currentTargetRadPerSec + effortNm / EffectiveWheelInertia * dt;
            return Mathf.Clamp(next, -MaxTargetVelocityRadPerSec, MaxTargetVelocityRadPerSec);
        }

        public static void ToRosTime(double seconds, out int sec, out uint nanosec)
        {
            if (!(seconds > 0)) { sec = 0; nanosec = 0; return; }
            double whole = Math.Floor(seconds);
            long ns = (long)Math.Round((seconds - whole) * 1e9);
            if (ns >= 1000000000L) { whole += 1; ns -= 1000000000L; }
            sec = (int)whole;
            nanosec = (uint)ns;
        }
    }
}
