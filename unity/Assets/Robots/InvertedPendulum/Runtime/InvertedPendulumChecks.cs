// 生成した倒立台車の構造が URDF と一致するかを確認する。
// Editor の検証メニューと EditMode テストから同じ条件を使う。
using UnityEngine;

namespace Robots.InvertedPendulum
{
    public static class InvertedPendulumChecks
    {
        public const float MassTolerance = 0.0001f;
        public const float PositionTolerance = 0.0005f;
        public const float InertiaTolerance = 0.000001f;

        public static bool TryValidate(InvertedPendulumRobot robot, out string error)
        {
            if (robot == null) { error = "InvertedPendulumRobot がありません"; return false; }
            if (!InvertedPendulumDimensions.TryValidate(out error)) return false;
            if (robot.baseBody == null) { error = "baseBody が未設定です"; return false; }
            if (robot.leftWheelBody == null) { error = "leftWheelBody が未設定です"; return false; }
            if (robot.rightWheelBody == null) { error = "rightWheelBody が未設定です"; return false; }
            if (robot.imuBody == null) { error = "imuBody が未設定です"; return false; }

            if (robot.baseBody.name != InvertedPendulumBuilder.BaseLinkName) { error = "車体の名前が base_link ではありません"; return false; }
            if (robot.leftWheelBody.name != InvertedPendulumBuilder.LeftWheelName) { error = "左車輪の名前が left_wheel_link ではありません"; return false; }
            if (robot.rightWheelBody.name != InvertedPendulumBuilder.RightWheelName) { error = "右車輪の名前が right_wheel_link ではありません"; return false; }
            if (robot.imuBody.name != InvertedPendulumBuilder.ImuLinkName) { error = "IMU の名前が imu_link ではありません"; return false; }

            if (robot.leftWheelBody.transform.parent != robot.baseBody.transform) { error = "left_wheel_link が base_link の子ではありません"; return false; }
            if (robot.rightWheelBody.transform.parent != robot.baseBody.transform) { error = "right_wheel_link が base_link の子ではありません"; return false; }
            if (robot.imuBody.transform.parent != robot.baseBody.transform) { error = "imu_link が base_link の子ではありません"; return false; }

            if (!Near(robot.baseBody.mass, InvertedPendulumDimensions.BaseMass)) { error = "車体の質量が URDF と一致しません"; return false; }
            if (!Near(robot.leftWheelBody.mass, InvertedPendulumDimensions.WheelMass)) { error = "左車輪の質量が URDF と一致しません"; return false; }
            if (!Near(robot.rightWheelBody.mass, InvertedPendulumDimensions.WheelMass)) { error = "右車輪の質量が URDF と一致しません"; return false; }
            if (!Near(robot.imuBody.mass, InvertedPendulumDimensions.ImuMass)) { error = "IMU の質量が URDF と一致しません"; return false; }
            float total = robot.baseBody.mass + robot.leftWheelBody.mass + robot.rightWheelBody.mass + robot.imuBody.mass;
            if (!Near(total, InvertedPendulumDimensions.TotalMass)) { error = "全体の質量が 0.50 kg と一致しません"; return false; }

            if (!NearVec(robot.baseBody.inertiaTensor, InvertedPendulumDimensions.BaseInertia)) { error = "車体の慣性が URDF と一致しません"; return false; }
            if (!NearVec(robot.leftWheelBody.inertiaTensor, InvertedPendulumDimensions.WheelInertia)) { error = "車輪の慣性が URDF と一致しません"; return false; }

            if (robot.leftWheelBody.jointType != ArticulationJointType.RevoluteJoint) { error = "左車輪の関節が回転関節ではありません"; return false; }
            if (robot.rightWheelBody.jointType != ArticulationJointType.RevoluteJoint) { error = "右車輪の関節が回転関節ではありません"; return false; }
            if (robot.imuBody.jointType != ArticulationJointType.FixedJoint) { error = "IMU の関節が固定関節ではありません"; return false; }

            if (!NearVec(robot.baseBody.transform.localPosition, new Vector3(0f, InvertedPendulumDimensions.BaseHeight, 0f), PositionTolerance)) { error = "base_link の高さが URDF と一致しません"; return false; }
            if (!NearVec(robot.leftWheelBody.transform.localPosition, InvertedPendulumDimensions.LeftWheelPosition, PositionTolerance)) { error = "左車輪の位置が URDF と一致しません"; return false; }
            if (!NearVec(robot.rightWheelBody.transform.localPosition, InvertedPendulumDimensions.RightWheelPosition, PositionTolerance)) { error = "右車輪の位置が URDF と一致しません"; return false; }
            if (!NearVec(robot.imuBody.transform.localPosition, InvertedPendulumDimensions.ImuPosition, PositionTolerance)) { error = "IMU の位置が URDF と一致しません"; return false; }

            error = null;
            return true;
        }

        static bool Near(float a, float b) => Mathf.Abs(a - b) <= MassTolerance;

        static bool NearVec(Vector3 a, Vector3 b) => NearVec(a, b, InertiaTolerance);

        static bool NearVec(Vector3 a, Vector3 b, float tol) =>
            Mathf.Abs(a.x - b.x) <= tol && Mathf.Abs(a.y - b.y) <= tol && Mathf.Abs(a.z - b.z) <= tol;
    }
}
