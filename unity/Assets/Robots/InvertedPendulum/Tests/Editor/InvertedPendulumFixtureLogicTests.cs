// EditMode tests for the startup fixture release decision
// (milestone 5).
using System.Collections.Generic;
using NUnit.Framework;

namespace Robots.InvertedPendulum.Tests
{
    public sealed class InvertedPendulumFixtureLogicTests
    {
        private static ReleaseDecider ReadyDecider()
        {
            var d = new ReleaseDecider();
            for (var i = 0; i <= 10; i++)
            {
                d.FeedGyro(i * 0.1, 0.0);
            }
            d.FeedDiagnostics("ACTIVE", "active_control", 0.01);
            d.FeedDiagnostics("ACTIVE", "active_control", 0.01);
            return d;
        }

        [Test]
        public void ReleasesWhenAllConditionsHold()
        {
            Assert.IsTrue(ReadyDecider().ShouldRelease);
        }

        [Test]
        public void NeedsTwoConsecutiveActivePolls()
        {
            var d = new ReleaseDecider();
            for (var i = 0; i <= 10; i++)
            {
                d.FeedGyro(i * 0.1, 0.0);
            }
            d.FeedDiagnostics("ACTIVE", "active_control", 0.0);
            Assert.IsFalse(d.ShouldRelease);
            d.FeedDiagnostics("CALIBRATING", "none", 0.0);
            d.FeedDiagnostics("ACTIVE", "active_control", 0.0);
            Assert.IsFalse(d.ShouldRelease, "a non-ACTIVE poll resets the count");
        }

        [Test]
        public void BlocksWhenPitchOutOfTolerance()
        {
            var d = ReadyDecider();
            d.FeedDiagnostics("ACTIVE", "active_control", 0.20);
            d.FeedDiagnostics("ACTIVE", "active_control", 0.20);
            Assert.IsFalse(d.ShouldRelease);
        }

        [Test]
        public void BlocksWhenGyroRampsWhileHeld()
        {
            var d = new ReleaseDecider();
            // The falling signature: gyro ramping while held.
            for (var i = 0; i <= 10; i++)
            {
                d.FeedGyro(i * 0.1, i * 0.37);
            }
            d.FeedDiagnostics("ACTIVE", "active_control", 0.0);
            d.FeedDiagnostics("ACTIVE", "active_control", 0.0);
            Assert.IsFalse(d.ShouldRelease);
        }

        [Test]
        public void BlocksBeforeGyroWindowFills()
        {
            var d = new ReleaseDecider();
            d.FeedGyro(0.0, 0.0);
            d.FeedGyro(0.2, 0.0);
            d.FeedDiagnostics("ACTIVE", "active_control", 0.0);
            d.FeedDiagnostics("ACTIVE", "active_control", 0.0);
            Assert.IsFalse(d.ShouldRelease);
        }

        [Test]
        public void ParsesControllerStatusValues()
        {
            var values = new[]
            {
                new KeyValuePair<string, string>("control_state", "ACTIVE"),
                new KeyValuePair<string, string>("gate_reason", "active_control"),
                new KeyValuePair<string, string>("signed_pitch", "-0.012"),
                new KeyValuePair<string, string>("other", "x"),
            };
            Assert.IsTrue(ReleaseDecider.TryParseStatus(values, out var state, out var gate, out var pitch));
            Assert.AreEqual("ACTIVE", state);
            Assert.AreEqual("active_control", gate);
            Assert.AreEqual(-0.012, pitch, 1e-9);
            Assert.IsFalse(ReleaseDecider.TryParseStatus(
                new[] { new KeyValuePair<string, string>("control_state", "ACTIVE") },
                out _, out _, out _));
        }
    }
}
