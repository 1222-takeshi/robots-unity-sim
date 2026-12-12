// InvertedPendulumBuilder / Checks の EditMode テスト。
using NUnit.Framework;
using UnityEngine;

namespace Robots.InvertedPendulum.Tests
{
    public class InvertedPendulumBuilderTests
    {
        GameObject root;

        [TearDown]
        public void TearDown()
        {
            if (root != null) Object.DestroyImmediate(root);
        }

        [Test]
        public void BuiltRobotPassesValidation()
        {
            var robot = InvertedPendulumBuilder.Build();
            root = robot.gameObject;
            Assert.IsTrue(InvertedPendulumChecks.TryValidate(robot, out string error), error);
        }

        [Test]
        public void DimensionsMatchUrdfTotals()
        {
            Assert.AreEqual(0.50f, InvertedPendulumDimensions.TotalMass, 1e-6f);
            Assert.AreEqual(0.07f, InvertedPendulumDimensions.BaseHeight, 1e-6f);
            Assert.AreEqual(0.035f, InvertedPendulumDimensions.WheelRadius, 1e-6f);
        }

        [Test]
        public void TamperedMassFailsValidation()
        {
            var robot = InvertedPendulumBuilder.Build();
            root = robot.gameObject;
            robot.baseBody.mass = 0.90f;
            Assert.IsFalse(InvertedPendulumChecks.TryValidate(robot, out _));
        }

        [Test]
        public void WheelsAreRevoluteAndImuIsFixed()
        {
            var robot = InvertedPendulumBuilder.Build();
            root = robot.gameObject;
            Assert.AreEqual(ArticulationJointType.RevoluteJoint, robot.leftWheelBody.jointType);
            Assert.AreEqual(ArticulationJointType.RevoluteJoint, robot.rightWheelBody.jointType);
            Assert.AreEqual(ArticulationJointType.FixedJoint, robot.imuBody.jointType);
            Assert.AreEqual(ArticulationDriveType.Velocity, robot.leftWheelBody.xDrive.driveType);
        }
    }
}
