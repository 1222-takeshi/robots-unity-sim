// 仮想 Pico の本体（UnityEngine に依存しない、時刻は外から渡す）。
// 仕様の正は diff-drive-robot の tools/mock_pico/mock_pico.py の MockPico。
// 実時間は「行を出す速さ」を決めるだけ。真の姿勢は仮想時間で進み、
// 制御周期ごとにちょうど ctrl_period ぶん進む（FR-M-11）。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace Robots.DiffDrive
{
    /// <summary>コアが記録する出来事。サーバがログへ流す。</summary>
    public struct VirtualPicoEvent
    {
        public double Time;
        public string Name;
        public string Detail;

        public VirtualPicoEvent(double time, string name, string detail)
        {
            Time = time;
            Name = name;
            Detail = detail;
        }

        public override string ToString()
        {
            return string.IsNullOrEmpty(Detail) ? Name : Name + " " + Detail;
        }
    }

    /// <summary>
    /// 車体側の実測値を 1 制御周期ぶん返すための受け口。
    /// true を返すと、その周期の ENC / IMU 行は内部モデルの代わりにこの値で作る。
    /// encRpm はファームウェア単位の rpm、imuYawDeg は度、gyroZDegPerSec は度/秒。
    /// </summary>
    public delegate bool VirtualPicoFeedbackProvider(
        out double encRpmLeft, out double encRpmRight, out double imuYawDeg, out double gyroZDegPerSec);

    public sealed class VirtualPicoCore
    {
        /// <summary>ホストがこれより長く止まったら周期時計を現在時刻に合わせ直す [s]。</summary>
        public const double ResyncSec = 1.0;
        const double Eps = 1e-9; // 周期時計の浮動小数点の許容誤差 [s]

        readonly VirtualPicoWheelModel wheel;
        readonly VirtualPicoBody body;
        readonly double period;
        VirtualPicoLineSplitter splitter = new VirtualPicoLineSplitter();
        readonly VirtualPicoVelCommand cmd = new VirtualPicoVelCommand();

        double tVirt;       // 仮想時間 = 周期数 * ctrl_period
        double cycleStart;  // 現在の周期が始まった実時間
        double done;        // 現在の周期で積分済みの秒数

        public VirtualPicoCore(VirtualPicoWheelModel wheel, VirtualPicoBody body, double now = 0.0)
        {
            this.wheel = wheel ?? throw new ArgumentNullException(nameof(wheel));
            this.body = body ?? throw new ArgumentNullException(nameof(body));
            period = wheel.CtrlPeriod;
            cycleStart = now;
        }

        /// <summary>コアの状態を触る側（サーバ・Unity メインスレッド）がそろえるためのロック。</summary>
        public object SyncRoot { get; } = new object();

        public List<VirtualPicoEvent> Events { get; } = new List<VirtualPicoEvent>();

        /// <summary>車体実測の受け口。null なら内部モデル（モックと同じ計算）で ENC / IMU を作る。</summary>
        public VirtualPicoFeedbackProvider FeedbackProvider { get; set; }

        public VirtualPicoWheelModel Wheel => wheel;
        public VirtualPicoBody Body => body;
        public long Cycles { get; private set; }
        public double VirtualTime => tVirt;
        public int TargetLeft => cmd.Left;
        public int TargetRight => cmd.Right;

        /// <summary>新しい接続が来たとき。前の接続の途中だった行を捨てる。</summary>
        public void OnConnect()
        {
            splitter = new VirtualPicoLineSplitter();
        }

        /// <summary>受信バイト列を取り込む（FR-M-3/6/7）。</summary>
        public void OnRx(byte[] data, int count, double now)
        {
            ExpireWatchdog(now); // 新しい VEL がウォッチドッグを更新する前に、古い指令で判定する
            foreach (byte[] line in splitter.Feed(data, count))
            {
                if (cmd.Apply(line, now))
                {
                    wheel.SetTarget(cmd.Left, cmd.Right, now);
                }
                else
                {
                    Events.Add(new VirtualPicoEvent(now, "invalid_line", AsciiRepr(line)));
                }
            }
        }

        public void OnRx(byte[] data, double now)
        {
            OnRx(data, data == null ? 0 : data.Length, now);
        }

        void IntegrateTo(double upto, double omegaLeft, double omegaRight)
        {
            if (upto > done)
            {
                body.Advance(omegaLeft, omegaRight, upto - done);
                done = upto;
            }
        }

        void ExpireWatchdog(double now)
        {
            double omegaLeft = wheel.OmegaLeft;
            double omegaRight = wheel.OmegaRight;
            if (wheel.CheckWatchdog(now))
            {
                Events.Add(new VirtualPicoEvent(now, "watchdog",
                    omegaLeft != 0.0 || omegaRight != 0.0 ? "moving" : "idle"));
                // 停止までの動きも数に入れる: 止まる前の角速度で経過ぶんを積分する
                double phase = now - cycleStart;
                IntegrateTo(Math.Min(Math.Max(phase, 0.0), period), omegaLeft, omegaRight);
                body.Advance(0.0, 0.0, 0.0); // ここから角速度は 0（gz も 0 になる）
            }
        }

        /// <summary>時刻 now まで進め、この呼び出しで送るべき行を返す。</summary>
        public List<string> Tick(double now)
        {
            var lines = new List<string>(2);
            ExpireWatchdog(now);
            double phase = now - cycleStart;
            if (phase < period - Eps) return lines;
            IntegrateTo(period, wheel.OmegaLeft, wheel.OmegaRight);
            Cycles++;
            tVirt = Cycles * period;
            done = 0.0;
            string enc = wheel.Step();
            cycleStart += period;
            if (now - cycleStart > ResyncSec)
            {
                Events.Add(new VirtualPicoEvent(now, "resync",
                    (now - cycleStart).ToString("F3", CultureInfo.InvariantCulture)));
                cycleStart = now;
            }
            VirtualPicoFeedbackProvider provider = FeedbackProvider;
            if (provider != null && provider(out double fEncL, out double fEncR, out double fYaw, out double fGz))
            {
                lines.Add(VirtualPicoFormat.EncLine(fEncL, fEncR));
                lines.Add(VirtualPicoFormat.ImuLine(
                    VirtualPicoFormat.WrapYawDeg(fYaw), VirtualPicoFormat.RoundGz(fGz)));
                return lines;
            }
            if (enc != null) lines.Add(enc);
            lines.Add(body.ImuLine());
            return lines;
        }

        /// <summary>即時停止。切断時はウォッチドッグに任せるが、サーバ停止時はここで止める。</summary>
        public void ForceStop()
        {
            cmd.Reset();
            wheel.ForceStop();
            body.Advance(0.0, 0.0, 0.0);
        }

        /// <summary>
        /// コア全体を初期状態に戻す（/sim/reset 用）。指令・車輪・姿勢・周期時計を、
        /// 作り直した直後の状態にそろえる。now はサーバの時計で渡すこと。
        /// 接続の有無とフィードバックの受け口は状態ではないので触らない。
        /// </summary>
        public void Reset(double now)
        {
            cmd.Reset();
            wheel.Reset();
            body.Reset();
            splitter = new VirtualPicoLineSplitter();
            Cycles = 0;
            tVirt = 0.0;
            done = 0.0;
            cycleStart = now;
            Events.Add(new VirtualPicoEvent(now, "reset", ""));
        }

        /// <summary>車体へ渡す指令のスナップショット（ロックを取って読む）。</summary>
        public void GetCommandSnapshot(out int targetLeft, out int targetRight,
            out double omegaLeft, out double omegaRight)
        {
            lock (SyncRoot)
            {
                targetLeft = cmd.Left;
                targetRight = cmd.Right;
                omegaLeft = wheel.OmegaLeft;
                omegaRight = wheel.OmegaRight;
            }
        }

        // Python の ascii(bytes) に近い見た目にする（ログ専用）。
        static string AsciiRepr(byte[] line)
        {
            var sb = new StringBuilder("b'");
            foreach (byte c in line)
            {
                if (c >= 0x20 && c < 0x7F && c != (byte)'\'' && c != (byte)'\\')
                    sb.Append((char)c);
                else
                    sb.Append("\\x").Append(c.ToString("x2", CultureInfo.InvariantCulture));
            }
            sb.Append('\'');
            return sb.ToString();
        }
    }
}
