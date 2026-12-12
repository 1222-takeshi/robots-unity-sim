// Pico ファームウェアの制御ループの車輪モデル（UnityEngine に依存しない、時刻は外から渡す）。
// 仕様の正は diff-drive-robot の tools/mock_pico/wheel_model.py。
// ファームウェアはパルス換算に firmwareEncoderSlits (F) を使うが、車輪は実際には
// P_true パルス/回転で回るため、ランプ値 R rpm のとき車輪は R * F / P_true rpm で回る（DQ-9）。
// PI 制御そのものはモデル化しない。
using System;

namespace Robots.DiffDrive
{
    public sealed class VirtualPicoWheelModel
    {
        readonly double targetRpmMaxFw;
        readonly double rampStep;
        readonly double watchdogSec;
        readonly double pTrue;
        readonly double f;
        readonly bool quantize;
        readonly bool signedEnc;
        readonly bool fwStopDir;

        readonly int[] target = { 0, 0 };        // 最後に受けた有効な VEL（左, 右）
        readonly double[] sign = { 1.0, 1.0 };   // 0 でない目標の符号（最後のもの）
        readonly double[] ramp = { 0.0, 0.0 };   // ファームウェア（F スリット）単位の rpm
        readonly double[] omega = { 0.0, 0.0 };  // 車輪の実際の角速度 [rad/s]
        readonly double[] carry = { 0.0, 0.0 };  // 端数パルス（quantize 用）
        double? lastCmd;

        public VirtualPicoWheelModel(
            double targetRpmMaxFw = 50.0, double rampRpmPerStep = 5.0, double ctrlPeriod = 0.1,
            double watchdogSec = 0.3, double trueEncoderSlits = 20.0, double trueEncoderGearRatio = 1.0,
            double encoderEdgesPerSlit = 1.0, double firmwareEncoderSlits = 24.0,
            bool quantize = false, bool signedEnc = false, bool fwStopDir = false)
        {
            this.targetRpmMaxFw = targetRpmMaxFw;
            rampStep = rampRpmPerStep;
            CtrlPeriod = ctrlPeriod;
            this.watchdogSec = watchdogSec;
            pTrue = trueEncoderSlits * trueEncoderGearRatio * encoderEdgesPerSlit;
            f = firmwareEncoderSlits;
            this.quantize = quantize;
            this.signedEnc = signedEnc;
            this.fwStopDir = fwStopDir;
        }

        public double CtrlPeriod { get; }
        public int TargetLeft => target[0];
        public int TargetRight => target[1];
        public double RampLeft => ramp[0];
        public double RampRight => ramp[1];
        public double OmegaLeft => omega[0];
        public double OmegaRight => omega[1];

        public string Describe()
        {
            return "P_true=" + pTrue.ToString("G", System.Globalization.CultureInfo.InvariantCulture)
                + " F=" + f.ToString("G", System.Globalization.CultureInfo.InvariantCulture)
                + " F/P_true=" + (f / pTrue).ToString("F4", System.Globalization.CultureInfo.InvariantCulture);
        }

        /// <summary>有効な VEL 行を適用する（FR-M-7）: 目標とウォッチドッグ時刻を更新する。</summary>
        public void SetTarget(int left, int right, double now)
        {
            target[0] = left;
            target[1] = right;
            for (int i = 0; i < 2; i++)
            {
                if (target[i] != 0) sign[i] = target[i] > 0 ? 1.0 : -1.0;
            }
            lastCmd = now;
        }

        /// <summary>
        /// FR-M-10: 有効な VEL が watchdogSec より長く来なければ、ランプを経ずに即停止する。
        /// 停止させたら true。
        /// </summary>
        public bool CheckWatchdog(double now)
        {
            if (lastCmd.HasValue && now - lastCmd.Value > watchdogSec + 1e-9)
            {
                target[0] = 0;
                target[1] = 0;
                ramp[0] = 0.0;
                ramp[1] = 0.0;
                omega[0] = 0.0;
                omega[1] = 0.0;
                lastCmd = null;
                return true;
            }
            return false;
        }

        // FR-M-13/14: 前の周期についてファームウェアが報告する rpm。
        double MeasuredRpm(int i)
        {
            double rpm;
            if (quantize)
            {
                double pulses = Math.Abs(omega[i]) * CtrlPeriod / (2.0 * Math.PI) * pTrue + carry[i];
                double n = Math.Floor(pulses + 1e-9);
                carry[i] = pulses - n;
                rpm = n * 60.0 / (f * CtrlPeriod);
            }
            else
            {
                rpm = Math.Abs(omega[i]) * 60.0 / (2.0 * Math.PI) * pTrue / f;
            }
            return signedEnc ? VirtualPicoFormat.CopySign(rpm, omega[i]) : rpm;
        }

        /// <summary>
        /// 制御周期 1 回ぶん（FR-M-9）。ENC 行を返す。完全停止中は null（行を送らない）。
        /// </summary>
        public string Step()
        {
            double measured0 = MeasuredRpm(0);
            double measured1 = MeasuredRpm(1);
            if (target[0] == 0 && target[1] == 0)
            {
                ramp[0] = Math.Max(ramp[0] - rampStep, 0.0);
                ramp[1] = Math.Max(ramp[1] - rampStep, 0.0);
                if (ramp[0] == 0.0 && ramp[1] == 0.0)
                {
                    omega[0] = 0.0;
                    omega[1] = 0.0;
                    return null;
                }
            }
            else
            {
                for (int i = 0; i < 2; i++)
                {
                    double goal = Math.Abs(target[i]) / 255.0 * targetRpmMaxFw;
                    double diff = goal - ramp[i];
                    ramp[i] += Math.Max(-rampStep, Math.Min(rampStep, diff));
                }
            }
            for (int i = 0; i < 2; i++)
            {
                double s = fwStopDir && target[i] == 0 ? 1.0 : sign[i];
                omega[i] = s * ramp[i] * f / pTrue * 2.0 * Math.PI / 60.0;
            }
            return VirtualPicoFormat.EncLine(measured0, measured1);
        }

        /// <summary>サーバ停止時などの即時停止。目標・ランプ・角速度をすべて 0 にする。</summary>
        public void ForceStop()
        {
            target[0] = 0;
            target[1] = 0;
            ramp[0] = 0.0;
            ramp[1] = 0.0;
            omega[0] = 0.0;
            omega[1] = 0.0;
            lastCmd = null;
        }

        /// <summary>初期状態に戻す。即時停止に加え、符号と端数パルスの保持も消す。</summary>
        public void Reset()
        {
            ForceStop();
            sign[0] = 1.0;
            sign[1] = 1.0;
            carry[0] = 0.0;
            carry[1] = 0.0;
        }
    }
}
