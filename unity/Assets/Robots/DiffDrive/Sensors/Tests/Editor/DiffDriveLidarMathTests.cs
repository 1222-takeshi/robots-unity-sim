// DiffDriveLidarMath の EditMode テスト。
using NUnit.Framework;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveLidarMathTests
    {
        [Test]
        public void DefaultsMatchDiffDriveRosConfiguration()
        {
            Assert.AreEqual("/scan", DiffDriveLidarMath.DefaultTopic);
            Assert.AreEqual("laser_frame", DiffDriveLidarMath.DefaultFrameId);
            Assert.AreEqual(0.12f, DiffDriveLidarMath.DefaultRangeMin, 1e-6f);
            Assert.AreEqual(8.0f, DiffDriveLidarMath.DefaultRangeMax, 1e-6f);
            Assert.AreEqual(5.0f, DiffDriveLidarMath.DefaultPublishRateHz, 1e-6f);
        }

        [Test]
        public void AnglesCoverCircleWithoutDuplicatingSeam()
        {
            Assert.AreEqual(-Mathf.PI, DiffDriveLidarMath.AngleAt(0, 360), 1e-6f);
            Assert.AreEqual(Mathf.PI / 180.0f, DiffDriveLidarMath.AngleIncrement(360), 1e-6f);
            Assert.AreEqual(Mathf.PI - Mathf.PI / 180.0f, DiffDriveLidarMath.AngleMax(360), 1e-6f);
            Assert.AreEqual(0.0f, DiffDriveLidarMath.AngleAt(360, 360), 1e-6f);
        }

        [Test]
        public void UnityDirectionMatchesRosPlanarDirection()
        {
            AssertDirection(0.0f, 0.0f, 0.0f, 1.0f);          // 前方
            AssertDirection(Mathf.PI / 2.0f, -1.0f, 0.0f, 0.0f); // 左
            AssertDirection(-Mathf.PI / 2.0f, 1.0f, 0.0f, 0.0f); // 右
            AssertDirection(Mathf.PI, 0.0f, 0.0f, -1.0f);        // 後方
        }

        [Test]
        public void RosDirectionIsCounterClockwiseFromForward()
        {
            DiffDriveLidarMath.RosDirection(Mathf.PI / 2.0f, out double x, out double y);
            Assert.AreEqual(0.0, x, 1e-6);
            Assert.AreEqual(1.0, y, 1e-6);
        }

        [Test]
        public void SanitizeRangeUsesZeroForInvalidValues()
        {
            Assert.AreEqual(0.0f, DiffDriveLidarMath.SanitizeRange(false, 1.0f, 0.12f, 8.0f));
            Assert.AreEqual(0.0f, DiffDriveLidarMath.SanitizeRange(true, 0.05f, 0.12f, 8.0f));
            Assert.AreEqual(0.0f, DiffDriveLidarMath.SanitizeRange(true, 8.5f, 0.12f, 8.0f));
            Assert.AreEqual(0.0f, DiffDriveLidarMath.SanitizeRange(true, float.NaN, 0.12f, 8.0f));
            Assert.AreEqual(0.0f, DiffDriveLidarMath.SanitizeRange(true, float.PositiveInfinity, 0.12f, 8.0f));
        }

        [Test]
        public void SanitizeRangeKeepsValidDistance()
        {
            Assert.AreEqual(0.12f, DiffDriveLidarMath.SanitizeRange(true, 0.12f, 0.12f, 8.0f), 1e-6f);
            Assert.AreEqual(3.25f, DiffDriveLidarMath.SanitizeRange(true, 3.25f, 0.12f, 8.0f), 1e-6f);
            Assert.AreEqual(8.0f, DiffDriveLidarMath.SanitizeRange(true, 8.0f, 0.12f, 8.0f), 1e-6f);
        }

        [Test]
        public void ConfigurationValidationRejectsImpossibleScan()
        {
            Assert.IsTrue(DiffDriveLidarMath.IsValidConfiguration(360, 0.12f, 8.0f, 5.0f));
            Assert.IsFalse(DiffDriveLidarMath.IsValidConfiguration(2, 0.12f, 8.0f, 5.0f));
            Assert.IsFalse(DiffDriveLidarMath.IsValidConfiguration(360, 8.0f, 0.12f, 5.0f));
            Assert.IsFalse(DiffDriveLidarMath.IsValidConfiguration(360, 0.12f, 8.0f, 0.0f));
        }

        static void AssertDirection(float angle, float expectedX, float expectedY, float expectedZ)
        {
            DiffDriveLidarMath.UnityLocalDirection(angle, out float x, out float y, out float z);
            Assert.AreEqual(expectedX, x, 1e-6f, $"angle={angle} x");
            Assert.AreEqual(expectedY, y, 1e-6f, $"angle={angle} y");
            Assert.AreEqual(expectedZ, z, 1e-6f, $"angle={angle} z");
        }
    }
}
