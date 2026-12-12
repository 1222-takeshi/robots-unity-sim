using NUnit.Framework;

namespace Robots.SimCommon.Tests
{
    public class SimResetCoreTests
    {
        [Test]
        public void NewSeq_Executes_ThenInFlightIgnoresResend()
        {
            var c = new SimResetCore();
            Assert.AreEqual(SimResetDecision.Execute, c.Decide(7, out _));
            Assert.AreEqual(SimResetDecision.Ignore, c.Decide(7, out _));
            Assert.AreEqual(1, c.InFlightCount);
        }

        [Test]
        public void CompletedSeq_Replays_WithSameStamp_AndNeverExecutesAgain()
        {
            var c = new SimResetCore();
            c.Decide(7, out _);
            c.Complete(7, 12.345);
            for (int i = 0; i < 3; i++)
            {
                Assert.AreEqual(SimResetDecision.Replay, c.Decide(7, out double stamp));
                Assert.AreEqual(12.345, stamp, 0.0);
            }
            Assert.AreEqual(0, c.InFlightCount);
        }

        [Test]
        public void DifferentSeq_ExecutesIndependently()
        {
            var c = new SimResetCore();
            c.Decide(1, out _); c.Complete(1, 1.0);
            Assert.AreEqual(SimResetDecision.Execute, c.Decide(2, out _));
        }

        [Test]
        public void Abort_AllowsReexecutionOfSameSeq()
        {
            var c = new SimResetCore();
            c.Decide(5, out _);
            c.Abort(5);
            Assert.AreEqual(SimResetDecision.Execute, c.Decide(5, out _));
        }

        [Test]
        public void Capacity_EvictsOldestDone()
        {
            var c = new SimResetCore(2);
            for (uint s = 1; s <= 3; s++) { c.Decide(s, out _); c.Complete(s, s); }
            Assert.AreEqual(2, c.DoneCount);
            Assert.AreEqual(SimResetDecision.Execute, c.Decide(1, out _)); // 追い出された
            Assert.AreEqual(SimResetDecision.Replay, c.Decide(3, out _));
        }

        [TestCase("0", true, 0u)]
        [TestCase("1", true, 1u)]
        [TestCase("4294967295", true, 4294967295u)]
        [TestCase("4294967296", false, 0u)]
        [TestCase("", false, 0u)]
        [TestCase("01", false, 0u)]
        [TestCase("-1", false, 0u)]
        [TestCase("+1", false, 0u)]
        [TestCase(" 1", false, 0u)]
        [TestCase("1.0", false, 0u)]
        [TestCase("abc", false, 0u)]
        [TestCase("99999999999", false, 0u)]
        public void TryParseSeq(string frameId, bool ok, uint expected)
        {
            Assert.AreEqual(ok, SimResetCore.TryParseSeq(frameId, out uint seq));
            if (ok) Assert.AreEqual(expected, seq);
        }

        [Test]
        public void TryParseSeq_Null_IsRejected()
        {
            Assert.IsFalse(SimResetCore.TryParseSeq(null, out _));
        }
    }
}
