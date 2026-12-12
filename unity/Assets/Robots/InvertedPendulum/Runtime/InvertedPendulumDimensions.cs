// 倒立台車の寸法・質量の定義。値はすべて取り込み済み URDF
// (unity/Assets/Robots/InvertedPendulum/Urdf/balance_bot.urdf) の写しで、
// Unity 側で独自の値は作らない。座標は Unity の軸 (x=左右, y=上, z=前) に
// 変換済み (URDF の x=前, y=左, z=上 に対応)。
using UnityEngine;

namespace Robots.InvertedPendulum
{
    public static class InvertedPendulumDimensions
    {
        // 車体 (base_link): URDF の box 0.14 x 0.11 x 0.06, 質量 0.45 kg
        public static readonly Vector3 BaseSize = new Vector3(0.11f, 0.06f, 0.14f);
        public const float BaseMass = 0.45f;
        // URDF 慣性 (ixx, iyy, izz) = (0.000589, 0.000870, 0.001189) を Unity 軸へ
        public static readonly Vector3 BaseInertia = new Vector3(0.000870f, 0.001189f, 0.000589f);
        // base_footprint から base_link までの高さ (URDF: 2 * wheel_radius)
        public const float BaseHeight = 0.07f;

        // 車輪: 半径 0.035, 幅 0.01, 質量 0.02 kg
        public const float WheelRadius = 0.035f;
        public const float WheelWidth = 0.01f;
        public const float WheelMass = 0.02f;
        // URDF 慣性 (0.00000629, 0.00000629, 0.00001225) を Unity 軸へ (車軸は Unity x)
        public static readonly Vector3 WheelInertia = new Vector3(0.00000629f, 0.00001225f, 0.00000629f);
        // 関節の摩擦 (URDF の xacro 引数 wheel_joint_friction の既定値)
        public const float WheelJointFriction = 0.01f;

        // 車輪関節の位置 (base_link 基準, Unity 軸): 左右 0.055, 下 0.035
        public static readonly Vector3 LeftWheelPosition = new Vector3(-0.055f, -0.035f, 0f);
        public static readonly Vector3 RightWheelPosition = new Vector3(0.055f, -0.035f, 0f);

        // IMU (imu_link): URDF の box 0.04 x 0.03 x 0.01, 質量 0.01 kg, 位置 (0.05, 0, 0.04)
        public static readonly Vector3 ImuSize = new Vector3(0.03f, 0.01f, 0.04f);
        public const float ImuMass = 0.01f;
        public static readonly Vector3 ImuPosition = new Vector3(0f, 0.04f, 0.05f);

        public const float TotalMass = BaseMass + 2f * WheelMass + ImuMass; // 0.50 kg

        public static bool TryValidate(out string error)
        {
            if (BaseMass <= 0f || WheelMass <= 0f || ImuMass <= 0f) { error = "質量が正の値ではありません"; return false; }
            if (WheelRadius <= 0f || WheelWidth <= 0f) { error = "車輪寸法が正の値ではありません"; return false; }
            if (Mathf.Abs(BaseHeight - 2f * WheelRadius) > 1e-6f) { error = "車体の高さが車輪半径の 2 倍と一致しません"; return false; }
            error = null;
            return true;
        }
    }
}
