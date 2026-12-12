// VirtualPicoCore の EditMode テスト。
// 期待値は diff-drive-robot の tools/mock_pico/tests/test_virtual_time.py に合わせている。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    public class VirtualPicoCoreTests
    {
        static VirtualPicoCore NewCore()
        {
            return new VirtualPicoCore(new VirtualPicoWheelModel(), new VirtualPicoBody(), 0.0);
        }

        static byte[] Vel(int l, int r)
        {
            return Encoding.ASCII.GetBytes("VEL " + l + " " + r + "\n");
        }

        static double GzOf(string imuLine)
        {
            return double.Parse(imuLine.Split(' ')[6], CultureInfo.InvariantCulture);
        }

        static (VirtualPicoWheelModel, VirtualPicoBody) Ideal(int cycles, int velL, int velR)
        {
            var m = new VirtualPicoWheelModel();
            var body = new VirtualPicoBody();
            m.SetTarget(velL, velR, 0.0);
            for (int i = 0; i < cycles; i++)
            {
                body.Advance(m.OmegaLeft, m.OmegaRight, 0.1);
                m.Step();
            }
            return (m, body);
        }

        [Test]
        public void ImuLinesAreExactlyOnePeriodApartInVirtualTime()
        {
            var core = NewCore();
            var stamps = new List<int>();
            core.OnRx(Vel(100, 100), 0.0);
            for (int k = 1; k <= 3000; k++)
            {
                foreach (string line in core.Tick(k * 0.001))
                    if (line.StartsWith("IMU ")) stamps.Add(k);
            }
            var expected = new List<int>();
            for (int k = 100; k <= 3000; k += 100) expected.Add(k);
            Assert.AreEqual(expected.ToArray(), stamps.ToArray());
        }

        [Test]
        public void JitteredCyclesGiveTheIdealTruth()
        {
            // FR-M-11: 各周期が最大で周期の 5% 遅れて処理されても、真値は理想と一致する
            double[] jitter = { 0.05, -0.05, 0.03, -0.02, 0.0, 0.04, -0.04, 0.01 };
            var core = NewCore();
            double t = 0.0, nextCmd = 0.0;
            for (int k = 0; k < 50; k++)
            {
                double end = 0.1 * (k + 1) + 0.1 * Math.Abs(jitter[k % jitter.Length]);
                while (t < end)
                {
                    t = Math.Min(t + 0.001, end);
                    if (t >= nextCmd)
                    {
                        core.OnRx(Vel(100, 100), t);
                        nextCmd += 0.2;
                    }
                    core.Tick(t);
                }
            }
            Assert.AreEqual(50, core.Cycles);
            Assert.AreEqual(5.0, core.VirtualTime, 1e-12);
            var (_, refBody) = Ideal(50, 100, 100);
            Assert.AreEqual(refBody.X, core.Body.X, 1e-12);
            Assert.Greater(core.Body.X, 0.35);
        }

        [Test]
        public void LateHostRunsOneCyclePerTick()
        {
            var core = NewCore();
            core.OnRx(Vel(100, 100), 0.0);
            int imu = 0;
            foreach (double t in new[] { 0.05, 0.25, 0.26, 0.27 })
                foreach (string line in core.Tick(t))
                    if (line.StartsWith("IMU ")) imu++;
            Assert.AreEqual(2, core.Cycles);
            Assert.AreEqual(2, imu);
        }

        [Test]
        public void LongStallRestartsTheCycleClock()
        {
            var core = NewCore();
            core.Tick(5.0);
            Assert.AreEqual(1, core.Cycles);
            Assert.AreEqual(1, core.Events.Count);
            Assert.AreEqual("resync", core.Events[0].Name);
            Assert.IsEmpty(core.Tick(5.05));
            Assert.AreEqual(1, core.Tick(5.1).Count);
        }

        [Test]
        public void WatchdogIntegratesMotionBeforeMidCycleStop()
        {
            // FR-M-10/11: 周期の途中で止まっても、止まるまでの動きは積分される
            var core = NewCore();
            core.OnRx(Vel(-100, 100), 0.01);
            for (int k = 1; k <= 310; k++) core.Tick(k * 0.001);
            Assert.Greater(Math.Abs(GzOf(core.Body.ImuLine())), 1.0); // まだ回っている
            core.Tick(0.311); // VEL から 301 ms、4 周期目の 11 ms 地点
            Assert.AreEqual(1, core.Events.Count);
            Assert.AreEqual("watchdog", core.Events[0].Name);
            Assert.AreEqual(0.0, core.Wheel.OmegaLeft);
            Assert.AreEqual(0.0, core.Wheel.OmegaRight);
            Assert.AreEqual("0.00", core.Body.ImuLine().Split(' ')[6].Trim());

            var (refWheel, refBody) = Ideal(3, -100, 100);
            double movedYaw = refBody.Yaw;
            double elapsed = core.Events[0].Time - 0.3; // cycle_start は 3 周期ぶんで 0.3
            refBody.Advance(refWheel.OmegaLeft, refWheel.OmegaRight, elapsed);
            Assert.Greater(Math.Abs(refBody.Yaw - movedYaw), 0.01);
            Assert.AreEqual(refBody.Yaw, core.Body.Yaw, 1e-12);
            Assert.AreEqual(refBody.X, core.Body.X, 1e-12);

            var lines = new List<string>();
            for (int k = 312; k <= 400; k++) lines.AddRange(core.Tick(k * 0.001));
            var imu = lines.FindAll(x => x.StartsWith("IMU "));
            refBody.Advance(0.0, 0.0, 0.1 - elapsed);
            Assert.AreEqual(new[] { refBody.ImuLine() }, imu.ToArray());
        }

        [Test]
        public void VelAfterExpiryIsJudgedAgainstTheOldCommand()
        {
            // FR-M-10: 期限を過ぎて届いた VEL で、期限切れを隠してはいけない
            var core = NewCore();
            core.OnRx(Vel(100, 100), 0.0);
            for (int k = 1; k <= 300; k++) core.Tick(k * 0.001);
            Assert.Greater(core.Wheel.RampLeft, 0.0);
            Assert.IsEmpty(core.Events);
            core.OnRx(Vel(100, 100), 0.35); // tick を挟まず、古い VEL から 350 ms 後
            Assert.AreEqual(1, core.Events.Count);
            Assert.AreEqual("watchdog", core.Events[0].Name);
            Assert.AreEqual(0.0, core.Wheel.RampLeft);
            Assert.AreEqual(0.0, core.Wheel.OmegaLeft);
            Assert.AreEqual(100, core.Wheel.TargetLeft); // 新しい指令は停止のあとに効く
            core.Tick(0.4);
            Assert.AreEqual(5.0, core.Wheel.RampLeft);
        }

        [Test]
        public void InvalidLineDoesNotFeedWatchdog()
        {
            var core = NewCore();
            core.OnRx(Vel(100, 100), 0.0);
            core.OnRx(Encoding.ASCII.GetBytes("VEL 999 0\n"), 0.25);
            Assert.AreEqual(1, core.Events.Count);
            Assert.AreEqual("invalid_line", core.Events[0].Name);
            core.Tick(0.31); // 有効な VEL から 310 ms: 無効行ではウォッチドッグは延びない
            Assert.AreEqual("watchdog", core.Events[core.Events.Count - 1].Name);
            Assert.AreEqual(0.0, core.Wheel.OmegaLeft);
        }

        [Test]
        public void FeedbackProviderReplacesEncAndImu()
        {
            var core = NewCore();
            core.FeedbackProvider = (out double encL, out double encR, out double yaw, out double gz) =>
            {
                encL = 12.34; encR = -5.0; yaw = 370.0; gz = -0.004;
                return true;
            };
            core.OnRx(Vel(100, 100), 0.0);
            var lines = core.Tick(0.1);
            Assert.AreEqual(2, lines.Count);
            Assert.AreEqual("ENC 12.34 -5.00\n", lines[0]);
            Assert.AreEqual("IMU 10.00 0.00 0.00 0.00 0.00 0.00\n", lines[1]);
            // 内部の車輪モデルも通常どおり進む（指令は車体へ渡る）
            Assert.AreEqual(5.0, core.Wheel.RampLeft);
        }

        [Test]
        public void ForceStopZeroesImmediately()
        {
            var core = NewCore();
            core.OnRx(Vel(200, 200), 0.0);
            core.Tick(0.1);
            core.Tick(0.2);
            Assert.Greater(core.Wheel.OmegaLeft, 0.0);
            core.ForceStop();
            Assert.AreEqual(0, core.TargetLeft);
            Assert.AreEqual(0.0, core.Wheel.OmegaLeft);
            Assert.AreEqual("0.00", core.Body.ImuLine().Split(' ')[6].Trim());
        }
    }
}
