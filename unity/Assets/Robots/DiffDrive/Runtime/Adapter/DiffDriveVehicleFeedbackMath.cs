// 車体の実測値を仮想 Pico のファームウェア単位へ直す換算（UnityEngine に依存しない）。
// 仕様の正は diff-drive-robot の tools/mock_pico/wheel_model.py の MeasuredRpm と、
// 車体の座標変換（Unity = (-ROS y, ROS z, ROS x)）である。
// - ENC: rpm = |ω| * 60 / (2π) * P_true / F
//   （P_true: 実エンコーダのパルス/回転、F: ファームウェア想定スリット数）。
//   既定は符号なし（大きさのみ）で、signedEnc のときだけ ω の符号を写す。
// - IMU: ROS の yaw / gz は、Unity の yaw / yaw 角速度の符号反転になる。
using System;

namespace Robots.DiffDrive
{
    public static class DiffDriveVehicleFeedbackMath
    {
        /// <summary>車輪角速度 [rad/s] をファームウェア単位の ENC rpm に換算する。</summary>
        public static double EncoderRpm(double omegaRadPerSec, double truePulsesPerRevolution,
            double firmwareSlits, bool signedEnc)
        {
            if (!(truePulsesPerRevolution > 0.0))
                throw new ArgumentOutOfRangeException(nameof(truePulsesPerRevolution), "正の値が必要です");
            if (!(firmwareSlits > 0.0))
                throw new ArgumentOutOfRangeException(nameof(firmwareSlits), "正の値が必要です");
            double rpm = Math.Abs(omegaRadPerSec) * 60.0 / (2.0 * Math.PI)
                * truePulsesPerRevolution / firmwareSlits;
            return signedEnc ? VirtualPicoFormat.CopySign(rpm, omegaRadPerSec) : rpm;
        }

        /// <summary>Unity の yaw [rad] を ROS の yaw [度] にする（符号反転）。</summary>
        public static double RosYawDeg(double unityYawRad)
        {
            return -unityYawRad * 180.0 / Math.PI;
        }

        /// <summary>Unity の yaw 角速度 [rad/s] を ROS の gz [度/秒] にする（符号反転）。</summary>
        public static double RosGyroZDegPerSec(double unityYawRateRadPerSec)
        {
            return -unityYawRateRadPerSec * 180.0 / Math.PI;
        }
    }
}
