// 車体の運動学と IMU 行（UnityEngine に依存しない）。
// 仕様の正は diff-drive-robot の tools/mock_pico/kinematics.py（FR-M-11/12）。
// 滑りのない理想的な差動駆動を、最大 1 ms の中点法サブステップで積分する。
// 真の車輪半径・トレッドはドライバ側パラメータとは別に持つ。
using System;

namespace Robots.DiffDrive
{
    public sealed class VirtualPicoBody
    {
        readonly double r; // r_true [m]
        readonly double b; // b_true [m]
        readonly double imuYawOffsetDeg;
        readonly double maxSubstep;

        double omegaL; // 直近に Advance へ渡された角速度（gz の元）
        double omegaR;

        public VirtualPicoBody(double wheelRadius = 0.0335915, double wheelSeparation = 0.12873,
            double imuYawOffsetDeg = 0.0, double maxSubstep = 0.001)
        {
            r = wheelRadius;
            b = wheelSeparation;
            this.imuYawOffsetDeg = imuYawOffsetDeg;
            this.maxSubstep = maxSubstep;
        }

        public double X { get; private set; }
        public double Y { get; private set; }
        /// <summary>巻き戻しなしのヨー [rad]、反時計回りが正。</summary>
        public double Yaw { get; private set; }

        /// <summary>車輪の実際の角速度から (v [m/s], w [rad/s]) を出す。</summary>
        public void Twist(double omegaLeft, double omegaRight, out double v, out double w)
        {
            v = r * (omegaRight + omegaLeft) / 2.0;
            w = r * (omegaRight - omegaLeft) / b;
        }

        /// <summary>与えた角速度で dt 秒ぶん進める。角速度は ImuLine のために保持する。</summary>
        public void Advance(double omegaLeft, double omegaRight, double dt)
        {
            omegaL = omegaLeft;
            omegaR = omegaRight;
            if (dt <= 0.0) return;
            Twist(omegaLeft, omegaRight, out double v, out double w);
            int n = Math.Max(1, (int)Math.Ceiling(dt / maxSubstep - 1e-9));
            double h = dt / n;
            for (int i = 0; i < n; i++)
            {
                double mid = Yaw + w * h / 2.0;
                X += v * Math.Cos(mid) * h;
                Y += v * Math.Sin(mid) * h;
                Yaw += w * h;
            }
        }

        /// <summary>姿勢と直近の角速度を初期状態（原点・yaw 0・停止）に戻す。</summary>
        public void Reset()
        {
            X = 0.0;
            Y = 0.0;
            Yaw = 0.0;
            omegaL = 0.0;
            omegaR = 0.0;
        }

        /// <summary>IMU のヨー [度、[0, 360))。オフセットを足し、小数2桁に丸めてから 360 で割る。</summary>
        public double ImuYawDeg()
        {
            return VirtualPicoFormat.WrapYawDeg(Yaw * 180.0 / Math.PI + imuYawOffsetDeg);
        }

        /// <summary>'IMU yaw pitch roll gx gy gz' 行。yaw は [0, 360) 度、gz は度/秒。</summary>
        public string ImuLine()
        {
            Twist(omegaL, omegaR, out _, out double w);
            return VirtualPicoFormat.ImuLine(ImuYawDeg(), VirtualPicoFormat.RoundGz(w * 180.0 / Math.PI));
        }
    }
}
