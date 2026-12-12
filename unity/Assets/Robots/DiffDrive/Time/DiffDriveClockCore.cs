// DiffDrive のシミュレーション時刻まわりの計算部。
// 時刻源は Unity の物理時刻 Time.fixedTimeAsDouble（Play / アプリ開始で 0、/sim/reset では戻らない）。
// ここでは ROS への送信に依存しない単調性の保持と、builtin_interfaces/Time への変換だけを行う。
using System;
using RosMessageTypes.BuiltinInterfaces;

namespace Robots.DiffDrive
{
    public static class DiffDriveTimeMath
    {
        /// <summary>時刻 [s] を builtin_interfaces/Time の (sec, nanosec) にする。負・NaN・無限大は 0。</summary>
        public static void ToRosTime(double seconds, out int sec, out uint nanosec)
        {
            if (!IsFinite(seconds) || seconds <= 0.0)
            {
                sec = 0;
                nanosec = 0;
                return;
            }

            double whole = Math.Floor(seconds);
            long ns = (long)Math.Round((seconds - whole) * 1e9);
            if (ns >= 1000000000L)
            {
                whole += 1.0;
                ns -= 1000000000L;
            }

            sec = (int)whole;
            nanosec = (uint)ns;
        }

        /// <summary>ROS 2 / ROS 1 で変わる TimeMsg のコンストラクタを吸収する。</summary>
        public static TimeMsg CreateTimeMsg(double seconds)
        {
            ToRosTime(seconds, out int sec, out uint nanosec);
#if ROS2
            return new TimeMsg(sec, nanosec);
#else
            return new TimeMsg((uint)sec, nanosec);
#endif
        }

        /// <summary>publish 周期 [Hz] と物理ステップ [s] から、何ステップごとに出すかを決める（最低 1）。</summary>
        public static int StepsPerPublish(double rateHz, double fixedDeltaSeconds)
        {
            if (!IsFinite(rateHz) || !IsFinite(fixedDeltaSeconds) || rateHz <= 0.0 || fixedDeltaSeconds <= 0.0)
                return 1;

            int steps = (int)Math.Round(1.0 / (rateHz * fixedDeltaSeconds));
            return steps < 1 ? 1 : steps;
        }

        public static bool IsFinite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }

    /// <summary>
    /// /clock に出す時刻の単調性を保つ小さな状態。
    /// 物理時刻が一時的に前回値より小さく見えても、前回値を返す。
    /// Reset は新しい Play セッション用で、/sim/reset から呼ぶものではない。
    /// </summary>
    public sealed class DiffDriveClockCore
    {
        double m_LastSeconds = double.NegativeInfinity;

        public bool HasSample => DiffDriveTimeMath.IsFinite(m_LastSeconds);
        public double LastSeconds => HasSample ? m_LastSeconds : 0.0;

        public double Sample(double physicsTimeSeconds)
        {
            double candidate = DiffDriveTimeMath.IsFinite(physicsTimeSeconds) && physicsTimeSeconds > 0.0
                ? physicsTimeSeconds
                : 0.0;

            if (HasSample && candidate < m_LastSeconds)
                return m_LastSeconds;

            m_LastSeconds = candidate;
            return candidate;
        }

        /// <summary>新しい Play セッションが始まったときだけ使う。エピソード中の /sim/reset では呼ばない。</summary>
        public void Reset()
        {
            m_LastSeconds = double.NegativeInfinity;
        }
    }
}
