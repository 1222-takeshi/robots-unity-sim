// InvertedPendulumRosMath の EditMode テスト。
using NUnit.Framework;
using UnityEngine;

namespace Robots.InvertedPendulum.Tests
{
    public class InvertedPendulumRosMathTests
    {
        [Test]
        public void TargetVelocityConversionKeepsSign()
        {
            Assert.AreEqual(2f * Mathf.Rad2Deg, InvertedPendulumRosMath.TargetVelocityToUnityDriveDeg(2f), 1e-4f);
            Assert.AreEqual(-3f * Mathf.Rad2Deg, InvertedPendulumRosMath.TargetVelocityToUnityDriveDeg(-3f), 1e-4f);
            float unityVel = 1.25f;
            float rosVel = InvertedPendulumRosMath.WheelVelocityRos(unityVel);
            Assert.AreEqual(unityVel * Mathf.Rad2Deg, InvertedPendulumRosMath.TargetVelocityToUnityDriveDeg(rosVel), 1e-4f);
        }

        [Test]
        public void GyroSignMatchesPitchRate()
        {
            // A forward tip about Unity +X: the pitch rate derived from the
            // published orientation must have the same sign as the published
            // gyro y. They disagreed (rate +0.500 vs gyro -0.500) before the
            // pseudovector fix of 2026-11-26.
            float omega = 0.5f, dt = 0.005f;
            InvertedPendulumRosMath.OrientationToRos(Quaternion.identity, out double x0, out double y0, out double z0, out double w0);
            InvertedPendulumRosMath.OrientationToRos(Quaternion.AngleAxis(omega * dt * Mathf.Rad2Deg, Vector3.right), out double x1, out double y1, out double z1, out double w1);
            double pitch0 = System.Math.Asin(System.Math.Clamp(2 * (w0 * y0 - z0 * x0), -1, 1));
            double pitch1 = System.Math.Asin(System.Math.Clamp(2 * (w1 * y1 - z1 * x1), -1, 1));
            double pitchRate = (pitch1 - pitch0) / dt;
            var gyro = InvertedPendulumRosMath.AngularVelocityToRos(new Vector3(omega, 0f, 0f));
            Assert.AreEqual(pitchRate, gyro.y, 1e-3);
            Assert.Greater(gyro.y, 0f);
        }

        [Test]
        public void IdentityOrientationMapsToIdentity()
        {
            InvertedPendulumRosMath.OrientationToRos(Quaternion.identity, out double x, out double y, out double z, out double w);
            Assert.AreEqual(0.0, x, 1e-9);
            Assert.AreEqual(0.0, y, 1e-9);
            Assert.AreEqual(0.0, z, 1e-9);
            Assert.AreEqual(1.0, w, 1e-9);
        }

        [Test]
        public void ForwardTipMapsToPositiveRosPitch()
        {
            // Unity の +x まわり +30 度は「上方向が前へ倒れる」回転で、
            // ROS では +y まわりの +30 度 (前方への倒れ) に対応する
            var q = Quaternion.AngleAxis(30f, Vector3.right);
            InvertedPendulumRosMath.OrientationToRos(q, out double x, out double y, out double z, out double w);
            double half = System.Math.Sin(System.Math.PI / 12.0); // sin(15 deg)
            double cos = System.Math.Cos(System.Math.PI / 12.0);
            Assert.AreEqual(0.0, x, 1e-6);
            Assert.AreEqual(half, y, 1e-6);
            Assert.AreEqual(0.0, z, 1e-6);
            Assert.AreEqual(cos, w, 1e-6);
        }

        [Test]
        public void VectorMapMatchesAxisCorrespondence()
        {
            Assert.AreEqual(new Vector3(1f, 0f, 0f), InvertedPendulumRosMath.VectorToRos(Vector3.forward));
            Assert.AreEqual(new Vector3(0f, 1f, 0f), InvertedPendulumRosMath.VectorToRos(-Vector3.right));
            Assert.AreEqual(new Vector3(0f, 0f, 1f), InvertedPendulumRosMath.VectorToRos(Vector3.up));
        }

        [Test]
        public void WheelQuantitiesKeepSign()
        {
            Assert.AreEqual(0.3f, InvertedPendulumRosMath.WheelPositionRos(0.3f), 1e-6f);
            Assert.AreEqual(-2.0f, InvertedPendulumRosMath.WheelVelocityRos(-2.0f), 1e-6f);
        }

        [Test]
        public void EffortIntegratesAndClamps()
        {
            float step = InvertedPendulumRosMath.IntegrateEffort(0f, 0.1f, 0.01f);
            Assert.AreEqual(0.1f / InvertedPendulumRosMath.EffectiveWheelInertia * 0.01f, step, 1e-4f);
            float clamped = InvertedPendulumRosMath.IntegrateEffort(29f, 10f, 1f);
            Assert.AreEqual(InvertedPendulumRosMath.MaxTargetVelocityRadPerSec, clamped, 1e-6f);
            Assert.AreEqual(0f, InvertedPendulumRosMath.IntegrateEffort(0f, 0f, 0.01f), 1e-9f);
        }

        [Test]
        public void RosTimeSplitsSecondsAndNanos()
        {
            InvertedPendulumRosMath.ToRosTime(1.5, out int sec, out uint nsec);
            Assert.AreEqual(1, sec);
            Assert.AreEqual(500000000u, nsec);
            InvertedPendulumRosMath.ToRosTime(-3, out sec, out nsec);
            Assert.AreEqual(0, sec);
            Assert.AreEqual(0u, nsec);
        }

        [Test]
        public void TopicNamesMatchControllerContract()
        {
            Assert.AreEqual("/imu", InvertedPendulumRosMath.ImuTopic);
            Assert.AreEqual("/joint_states", InvertedPendulumRosMath.JointStatesTopic);
            Assert.AreEqual("/left_wheel_effort_controller/commands", InvertedPendulumRosMath.LeftEffortTopic);
            Assert.AreEqual("/right_wheel_effort_controller/commands", InvertedPendulumRosMath.RightEffortTopic);
            Assert.AreEqual(new[] { "left_wheel_joint", "right_wheel_joint" }, InvertedPendulumRosMath.JointNames);
        }
    }
}
