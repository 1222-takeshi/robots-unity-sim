// DiffDriveClockCore / DiffDriveTimeMath の EditMode テスト。
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveClockCoreTests
    {
        [Test]
        public void RosTimeSplitsSecondsAndNanoseconds()
        {
            DiffDriveTimeMath.ToRosTime(12.345, out int sec, out uint nanosec);
            Assert.AreEqual(12, sec);
            Assert.AreEqual(345000000u, nanosec);
        }

        [Test]
        public void RosTimeCarriesRoundedNanoseconds()
        {
            DiffDriveTimeMath.ToRosTime(0.9999999999, out int sec, out uint nanosec);
            Assert.AreEqual(1, sec);
            Assert.AreEqual(0u, nanosec);
        }

        [Test]
        public void RosTimeClampsInvalidValuesToZero()
        {
            DiffDriveTimeMath.ToRosTime(-1.0, out int sec, out uint nanosec);
            Assert.AreEqual(0, sec);
            Assert.AreEqual(0u, nanosec);

            DiffDriveTimeMath.ToRosTime(double.NaN, out sec, out nanosec);
            Assert.AreEqual(0, sec);
            Assert.AreEqual(0u, nanosec);
        }

        [Test]
        public void StepsPerPublishMatchesRequestedRate()
        {
            Assert.AreEqual(40, DiffDriveTimeMath.StepsPerPublish(5.0, 0.005));
            Assert.AreEqual(4, DiffDriveTimeMath.StepsPerPublish(50.0, 0.005));
            Assert.AreEqual(1, DiffDriveTimeMath.StepsPerPublish(0.0, 0.005));
        }

        [Test]
        public void SampleNeverMovesBackward()
        {
            var core = new DiffDriveClockCore();
            Assert.AreEqual(1.0, core.Sample(1.0), 1e-12);
            Assert.AreEqual(1.0, core.Sample(0.5), 1e-12);
            Assert.AreEqual(1.5, core.Sample(1.5), 1e-12);
            Assert.IsTrue(core.HasSample);
            Assert.AreEqual(1.5, core.LastSeconds, 1e-12);
        }

        [Test]
        public void ResetAllowsANewPlaySessionToStartNearZero()
        {
            var core = new DiffDriveClockCore();
            Assert.AreEqual(10.0, core.Sample(10.0), 1e-12);
            core.Reset();
            Assert.IsFalse(core.HasSample);
            Assert.AreEqual(0.25, core.Sample(0.25), 1e-12);
        }

        [Test]
        public void InvalidFirstSamplePublishesZero()
        {
            var core = new DiffDriveClockCore();
            Assert.AreEqual(0.0, core.Sample(double.NaN), 1e-12);
            Assert.AreEqual(0.0, core.Sample(-3.0), 1e-12);
        }
    }
}
