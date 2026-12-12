// VirtualPicoWheelModel の EditMode テスト。
// 期待値は diff-drive-robot の tools/mock_pico/tests/test_wheel_model.py に合わせている。
using System;
using System.Globalization;
using NUnit.Framework;

namespace Robots.DiffDrive.Tests
{
    public class VirtualPicoWheelModelTests
    {
        static (double, double) EncValues(string line)
        {
            string[] parts = line.Split(' ');
            return (double.Parse(parts[1], CultureInfo.InvariantCulture),
                    double.Parse(parts[2], CultureInfo.InvariantCulture));
        }

        [Test]
        public void RampRows()
        {
            // AC-M-2: k 行目（k = 0, 1, ...）は R = min(5k, R_ss) を報告する
            var m = new VirtualPicoWheelModel();
            m.SetTarget(100, 100, 0.0);
            double rSs = 100.0 * 50.0 / 255.0;
            for (int k = 0; k < 15; k++)
            {
                var (left, _) = EncValues(m.Step());
                Assert.AreEqual(Math.Round(Math.Min(5.0 * k, rSs), 2), left, 1e-6, "row " + k);
            }
        }

        [Test]
        public void TrueWheelSpeedUsesFOverPTrue()
        {
            var m = new VirtualPicoWheelModel(trueEncoderSlits: 20.0, firmwareEncoderSlits: 24.0);
            m.SetTarget(255, -255, 0.0);
            for (int i = 0; i < 12; i++) m.Step();
            double w = 50.0 * 24.0 / 20.0 * 2.0 * Math.PI / 60.0;
            Assert.AreEqual(w, m.OmegaLeft, 1e-12);
            Assert.AreEqual(-w, m.OmegaRight, 1e-12);
            StringAssert.Contains("F/P_true=1.2000", m.Describe());
        }

        [Test]
        public void RowsAfterStop()
        {
            // AC-M-3: 停止後の ENC 行は ceil(R_ss/5) - 1 行で、そのあとは送らない
            var m = new VirtualPicoWheelModel();
            m.SetTarget(100, 100, 0.0);
            for (int i = 0; i < 20; i++) m.Step();
            m.SetTarget(0, 0, 2.0);
            int sent = 0;
            bool silenceStarted = false;
            for (int i = 0; i < 20; i++)
            {
                string line = m.Step();
                if (line != null)
                {
                    Assert.IsFalse(silenceStarted, "ENC が止まったあとに再開した");
                    sent++;
                }
                else
                {
                    silenceStarted = true;
                }
            }
            Assert.AreEqual((int)Math.Ceiling(100.0 * 50.0 / 255.0 / 5.0) - 1, sent);
            Assert.AreEqual(0.0, m.OmegaLeft);
            Assert.AreEqual(0.0, m.OmegaRight);
        }

        [Test]
        public void SignIsKeptWhileRampingDown()
        {
            var m = new VirtualPicoWheelModel();
            m.SetTarget(-100, 50, 0.0);
            for (int i = 0; i < 5; i++) m.Step();
            m.SetTarget(0, 0, 0.5);
            m.Step();
            Assert.Less(m.OmegaLeft, 0.0);
            Assert.Greater(m.OmegaRight, 0.0);
        }

        [Test]
        public void Watchdog()
        {
            // AC-M-4 / FR-M-10: 有効な VEL が 300 ms 来なければ即停止
            var m = new VirtualPicoWheelModel();
            m.SetTarget(100, 100, 1.0);
            for (int i = 0; i < 5; i++) m.Step();
            Assert.IsFalse(m.CheckWatchdog(1.300));
            Assert.IsTrue(m.CheckWatchdog(1.301));
            Assert.AreEqual(0.0, m.OmegaLeft);
            Assert.AreEqual(0.0, m.RampLeft);
            Assert.IsNull(m.Step());
        }

        [Test]
        public void QuantizedRows()
        {
            // AC-M-11: R は 60/(F*dt) の倍数になる
            var m = new VirtualPicoWheelModel(quantize: true);
            m.SetTarget(100, 100, 0.0);
            double unit = 60.0 / (24.0 * 0.1);
            for (int i = 0; i < 100; i++)
            {
                var (left, _) = EncValues(m.Step());
                Assert.AreEqual(Math.Round(left / unit), left / unit, 1e-6, "row " + i);
            }
        }

        [Test]
        public void SignedEnc()
        {
            var m = new VirtualPicoWheelModel(signedEnc: true);
            m.SetTarget(-100, 100, 0.0);
            m.Step();
            var (left, right) = EncValues(m.Step());
            Assert.Less(left, 0.0);
            Assert.Greater(right, 0.0);
        }

        [Test]
        public void FwStopDirTurnsForwardWithSameEnc()
        {
            // DQ-23: 目標 0 の車輪は前進側で減速する（ENC は符号なしなので見分けはつかない）
            var off = new VirtualPicoWheelModel();
            var on = new VirtualPicoWheelModel(fwStopDir: true);
            foreach (VirtualPicoWheelModel m in new[] { off, on })
            {
                m.SetTarget(-255, -255, 0.0);
                for (int i = 0; i < 12; i++) m.Step();
                m.SetTarget(0, 0, 1.2);
            }
            string encOff = null, encOn = null;
            for (int i = 0; i < 3; i++)
            {
                encOff = off.Step();
                encOn = on.Step();
            }
            Assert.AreEqual(encOff, encOn);
            Assert.Greater(on.OmegaLeft, 0.0);
            Assert.AreEqual(-off.OmegaLeft, on.OmegaLeft, 1e-12);
            Assert.Less(off.OmegaLeft, 0.0);
        }
    }
}
