// 仮想 Pico の行分割と VEL 解釈（UnityEngine に依存しない）。
// 仕様の正は diff-drive-robot の tools/mock_pico/protocol.py で、元は Pico ファームウェアの
// 受信ループ（main.cpp）と parse_velocity_command（protocol.cpp）の振る舞いを写したもの。
// ここもそれに合わせ、行の切り方・strtol の読み方・範囲チェックまで同じにする。
using System;
using System.Collections.Generic;
using System.Globalization;

namespace Robots.DiffDrive
{
    /// <summary>ENC / IMU 行の数値整形。Python の '%.2f' と同じく小数2桁・InvariantCulture。</summary>
    public static class VirtualPicoFormat
    {
        public static string F2(double value)
        {
            return value.ToString("F2", CultureInfo.InvariantCulture);
        }

        /// <summary>'ENC l r' 行。値はファームウェア単位の rpm（既定は符号なしの大きさ）。</summary>
        public static string EncLine(double rpmLeft, double rpmRight)
        {
            return "ENC " + F2(rpmLeft) + " " + F2(rpmRight) + "\n";
        }

        /// <summary>'IMU yaw pitch roll gx gy gz' 行。yaw は [0, 360) 度、gz は度/秒。</summary>
        public static string ImuLine(double yawDeg, double gyroZDegPerSec)
        {
            return "IMU " + F2(yawDeg) + " 0.00 0.00 0.00 0.00 " + F2(gyroZDegPerSec) + "\n";
        }

        /// <summary>度を [0, 360) に丸める。Python の round(x, 2) % 360.0 と同じ順序。
        /// Python の % は +0.0 を返すため、-0.0 は +0.0 にそろえる（'-0.00' と出さない）。</summary>
        public static double WrapYawDeg(double yawDeg)
        {
            double r = Math.Round(yawDeg, 2) % 360.0;
            if (r < 0.0) r += 360.0;
            if (r == 0.0) r = 0.0; // -0.0 を +0.0 にそろえる
            return r;
        }

        /// <summary>gz 用の丸め。Python の round(x, 2) + 0.0 と同じく -0.00 を 0.00 にする。</summary>
        public static double RoundGz(double gzDegPerSec)
        {
            double r = Math.Round(gzDegPerSec, 2);
            if (r == 0.0) r = 0.0; // -0.0 を +0.0 にそろえる
            return r;
        }

        internal static double CopySign(double magnitude, double signSource)
        {
            bool negative = signSource < 0.0
                || (signSource == 0.0 && BitConverter.DoubleToInt64Bits(signSource) < 0);
            return negative ? -magnitude : magnitude;
        }
    }

    /// <summary>
    /// バイト列を行に切る。ファームウェアの受信ループと同じ規則:
    /// CR / LF が行の終わり、空行は捨てる、1 行は最大 63 バイトで越えた分は捨てる（行自体は残す）。
    /// </summary>
    public sealed class VirtualPicoLineSplitter
    {
        /// <summary>main.cpp の char line_buf[64] に対応する 1 行の最大バイト数。</summary>
        public const int LineMax = 63;

        readonly List<byte> buffer = new List<byte>();

        /// <summary>data の先頭 count バイトを取り込み、完成した行を返す。</summary>
        public List<byte[]> Feed(byte[] data, int count)
        {
            var lines = new List<byte[]>();
            if (data == null) return lines;
            if (count > data.Length) count = data.Length;
            for (int i = 0; i < count; i++)
            {
                byte c = data[i];
                if (c == (byte)'\r' || c == (byte)'\n')
                {
                    if (buffer.Count > 0)
                    {
                        lines.Add(buffer.ToArray());
                        buffer.Clear();
                    }
                }
                else if (buffer.Count < LineMax)
                {
                    buffer.Add(c);
                }
            }
            return lines;
        }

        public List<byte[]> Feed(byte[] data)
        {
            return Feed(data, data == null ? 0 : data.Length);
        }
    }

    /// <summary>VEL 行の解釈。C の strncmp + strtol と同じ読み方をする。</summary>
    public static class VirtualPicoVelParser
    {
        public const int VelMin = -255;
        public const int VelMax = 255;

        static readonly byte[] CSpace = { (byte)' ', (byte)'\t', (byte)'\n', (byte)'\v', (byte)'\f', (byte)'\r' };

        static bool IsSpace(byte c)
        {
            for (int i = 0; i < CSpace.Length; i++) if (CSpace[i] == c) return true;
            return false;
        }

        // C strtol(base=10) の写し。読めなければ end == pos（開始位置）を返す。
        // 桁あふれは飽和させて読み進める（範囲チェックで弾かれるため結果は変わらない）。
        static long Strtol(byte[] s, int length, int pos, out int end)
        {
            int i = pos;
            while (i < length && IsSpace(s[i])) i++;
            long sign = 1;
            if (i < length && (s[i] == (byte)'+' || s[i] == (byte)'-'))
            {
                sign = s[i] == (byte)'-' ? -1 : 1;
                i++;
            }
            int start = i;
            long value = 0;
            while (i < length && s[i] >= (byte)'0' && s[i] <= (byte)'9')
            {
                if (value < 100000000000000000L) value = value * 10 + (s[i] - (byte)'0');
                i++;
            }
            if (i == start)
            {
                end = pos;
                return 0;
            }
            end = i;
            return sign * value;
        }

        /// <summary>有効な VEL 行なら true を返し、left / right（-255〜255）を出す。</summary>
        public static bool TryParse(byte[] line, out int left, out int right)
        {
            left = 0;
            right = 0;
            if (line == null) return false;
            int length = line.Length;
            int nul = Array.IndexOf(line, (byte)0);
            if (nul >= 0) length = nul; // C 文字列は最初の NUL で終わる
            if (length < 4 || line[0] != (byte)'V' || line[1] != (byte)'E' || line[2] != (byte)'L' || line[3] != (byte)' ')
                return false;
            long l = Strtol(line, length, 4, out int end);
            if (end == 4) return false;
            long r = Strtol(line, length, end, out int end2);
            if (end2 == end) return false;
            if (l < VelMin || l > VelMax || r < VelMin || r > VelMax) return false;
            left = (int)l;
            right = (int)r;
            return true;
        }

        /// <summary>文字列版。ASCII に変換してから解釈する。</summary>
        public static bool TryParse(string line, out int left, out int right)
        {
            left = 0;
            right = 0;
            if (line == null) return false;
            var bytes = new byte[line.Length];
            for (int i = 0; i < line.Length; i++) bytes[i] = line[i] <= 0x7F ? (byte)line[i] : (byte)'?';
            return TryParse(bytes, out left, out right);
        }
    }

    /// <summary>
    /// 現在の目標値とウォッチドッグ時刻。有効な行だけが両方を更新する（FR-M-7）。
    /// </summary>
    public sealed class VirtualPicoVelCommand
    {
        public int Left { get; private set; }
        public int Right { get; private set; }
        public double? LastValidTime { get; private set; }

        /// <summary>行を適用する。有効な行だった場合だけ true。</summary>
        public bool Apply(byte[] line, double now)
        {
            if (!VirtualPicoVelParser.TryParse(line, out int l, out int r)) return false;
            Left = l;
            Right = r;
            LastValidTime = now;
            return true;
        }

        public void Reset()
        {
            Left = 0;
            Right = 0;
            LastValidTime = null;
        }
    }
}
