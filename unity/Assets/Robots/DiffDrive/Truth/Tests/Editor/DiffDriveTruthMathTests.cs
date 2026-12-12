// DiffDriveTruthMath の EditMode テスト。
using System;
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveTruthMathTests
    {
        [Test]
        public void OriginMapsToOrigin()
        {
            DiffDriveTruthMath.RosPosition(0.0, 0.0, out double x, out double y);
            Assert.AreEqual(0.0, x);
            Assert.AreEqual(0.0, y);
        }

        [Test]
        public void UnityForwardIsRosX()
        {
            // Unity の +Z（前方）へ 1 m は ROS の +X へ 1 m。
            DiffDriveTruthMath.RosPosition(0.0, 1.0, out double x, out double y);
            Assert.AreEqual(1.0, x);
            Assert.AreEqual(0.0, y);
        }

        [Test]
        public void UnityRightIsRosNegativeY()
        {
            // Unity の +X（右）は ROS の -Y（右）に対応する。
            DiffDriveTruthMath.RosPosition(1.0, 0.0, out double x, out double y);
            Assert.AreEqual(0.0, x);
            Assert.AreEqual(-1.0, y);
        }

        [Test]
        public void YawZeroWhenFacingUnityForward()
        {
            Assert.AreEqual(0.0, DiffDriveTruthMath.RosYaw(0.0, 1.0));
        }

        [Test]
        public void YawPositiveWhenFacingUnityLeft()
        {
            // Unity の -X（左）を向くと ROS では +90 度（左）。
            double yaw = DiffDriveTruthMath.RosYaw(-1.0, 0.0);
            Assert.AreEqual(Math.PI / 2.0, yaw, 1e-12);
        }

        [Test]
        public void YawNegativeWhenFacingUnityRight()
        {
            double yaw = DiffDriveTruthMath.RosYaw(1.0, 0.0);
            Assert.AreEqual(-Math.PI / 2.0, yaw, 1e-12);
        }

        [Test]
        public void YawPiWhenFacingBackwards()
        {
            double yaw = DiffDriveTruthMath.RosYaw(0.0, -1.0);
            Assert.AreEqual(Math.PI, Math.Abs(yaw), 1e-12);
        }

        [Test]
        public void QuaternionIsPlanarAndUnitLength()
        {
            DiffDriveTruthMath.RosQuaternion(0.7, out double qx, out double qy, out double qz, out double qw);
            Assert.AreEqual(0.0, qx);
            Assert.AreEqual(0.0, qy);
            double norm = Math.Sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
            Assert.AreEqual(1.0, norm, 1e-12);
            // yaw の復元（2 * atan2(qz, qw)）が元の yaw に戻る。
            Assert.AreEqual(0.7, 2.0 * Math.Atan2(qz, qw), 1e-12);
        }

        [Test]
        public void ConfigurationValidation()
        {
            Assert.IsTrue(DiffDriveTruthMath.IsValidConfiguration("/sim/truth", "map", 20.0f));
            Assert.IsFalse(DiffDriveTruthMath.IsValidConfiguration("", "map", 20.0f));
            Assert.IsFalse(DiffDriveTruthMath.IsValidConfiguration("/sim/truth", "", 20.0f));
            Assert.IsFalse(DiffDriveTruthMath.IsValidConfiguration("/sim/truth", "map", 0.0f));
            Assert.IsFalse(DiffDriveTruthMath.IsValidConfiguration("/sim/truth", "map", float.NaN));
        }
    }
}
