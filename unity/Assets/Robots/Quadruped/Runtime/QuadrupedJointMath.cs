// Quadruped の関節指令・状態まわりの計算部（送受信や UnityEngine に依存しない）。
// 単位: ROS 側は rad / rad/s、ArticulationDrive の target・lowerLimit・upperLimit は度。
// 変換はこのファイルに集め、EditMode テスト（Tests/Editor）で確かめる。
// SO-101 の SO101JointMath と同型の構成で、関節表だけが機種依存の値になる。
using System;
using System.Collections.Generic;

namespace Robots.Quadruped
{
    /// <summary>1 関節ぶんの指令を検証した結果。</summary>
    public enum QuadrupedTargetStatus { Ok, Clamped, UnknownJoint, NotFinite }

    /// <summary>JointState の指令 1 通を検証した結果。Ok 以外はメッセージごと捨てる。</summary>
    public enum QuadrupedCommandStatus { Ok, Empty, LengthMismatch, DuplicateName }

    /// <summary>
    /// 指令が途切れたときの動作。Hold: 途切れた時点の位置を目標にする／KeepLastTarget: 最後の目標のまま。
    /// 脚式の安全状態の内容（保持／伏せ姿勢／即トルク OFF）は設計上の判断事項のため、ここでは決めない。
    /// SO-101 のコンポーネント既定と同じ Hold を置き、設定で差し替え可能に留める。
    /// </summary>
    public enum QuadrupedTimeoutBehavior { Hold, KeepLastTarget }

    public struct QuadrupedJointTarget
    {
        public string name;
        public int index;            // 関節表の並び（QuadrupedJointMath.JointNames の添字）
        public double requestedRad;  // 受け取った値
        public float targetDeg;      // ドライブに入れる値（符号と制限を反映済み）
        public QuadrupedTargetStatus status;
    }

    public static class QuadrupedJointMath
    {
        public const double Rad2Deg = 180.0 / Math.PI;
        public const double Deg2Rad = Math.PI / 180.0;

        // 関節表の並びは ROS 側の歩容ノード（quadruped_gait の JOINT_NAMES）と同じ。
        static readonly string[] s_JointNames =
            { "fl_hip_pitch", "fl_knee", "fr_hip_pitch", "fr_knee",
              "rl_hip_pitch", "rl_knee", "rr_hip_pitch", "rr_knee" };

        /// <summary>URDF（quadruped_description）の可動関節。この順で /joint_states に出す。呼ぶたびに新しい配列を返す。</summary>
        public static string[] JointNames => (string[])s_JointNames.Clone();

        public static int JointCount => s_JointNames.Length;

        public static string JointName(int index) { return s_JointNames[index]; }

        /// <summary>URDF の limit [rad]（股ピッチ: ±1.5708、膝: -3.1416〜0）。</summary>
        public static readonly double[] LowerRad = { -1.5708, -3.1416, -1.5708, -3.1416, -1.5708, -3.1416, -1.5708, -3.1416 };
        public static readonly double[] UpperRad = { 1.5708, 0.0, 1.5708, 0.0, 1.5708, 0.0, 1.5708, 0.0 };

        /// <summary>URDF の子リンク名（モデル生成スクリプトはこの名前の GameObject に ArticulationBody を付ける）。</summary>
        public static readonly string[] ChildLinks =
            { "fl_upper_link", "fl_lower_link", "fr_upper_link", "fr_lower_link",
              "rl_upper_link", "rl_lower_link", "rr_upper_link", "rr_lower_link" };

        public static int IndexOf(string jointName)
        {
            if (jointName == null) return -1;
            return Array.IndexOf(s_JointNames, jointName);
        }

        public static float RadToDeg(double rad) { return (float)(rad * Rad2Deg); }
        public static double DegToRad(double deg) { return deg * Deg2Rad; }

        /// <summary>
        /// ドライブ側の可動範囲 [deg]。sign = +1 なら URDF の [lower, upper] をそのまま度にする。
        /// sign = -1（URDF の正の向きとドライブの正の向きが逆）なら、上下を入れ替えて反転した [-upper, -lower] にする。
        /// </summary>
        public static void DriveLimitsDeg(int index, int sign, out float lowerDeg, out float upperDeg)
        {
            if (sign < 0)
            {
                lowerDeg = RadToDeg(-UpperRad[index]);
                upperDeg = RadToDeg(-LowerRad[index]);
            }
            else
            {
                lowerDeg = RadToDeg(LowerRad[index]);
                upperDeg = RadToDeg(UpperRad[index]);
            }
        }

        /// <summary>
        /// ROS の目標 [rad] をドライブの目標 [deg] にする。sign は URDF と Unity の回転の向きの対応（+1 か -1）。
        /// lowerDeg/upperDeg はドライブ側の範囲（sign = -1 なら DriveLimitsDeg で反転済みのもの）。
        /// </summary>
        public static float ToDriveTargetDeg(double rad, int sign, float lowerDeg, float upperDeg, out bool clamped)
        {
            double deg = rad * Rad2Deg * (sign < 0 ? -1.0 : 1.0);
            double lo = Math.Min(lowerDeg, upperDeg), hi = Math.Max(lowerDeg, upperDeg);
            clamped = deg < lo || deg > hi;
            if (deg < lo) deg = lo;
            if (deg > hi) deg = hi;
            return (float)deg;
        }

        /// <summary>ドライブの読み値（jointPosition は rad）を ROS の向きに戻す。</summary>
        public static double FromDriveRad(double driveRad, int sign) { return sign < 0 ? -driveRad : driveRad; }

        /// <summary>
        /// JointState の name/position を検証して、関節ごとの目標に変える。
        /// - name が空、position の長さが name と違う、関節名が重複している、のどれかならメッセージごと捨てる
        /// - 知らない名前・NaN/Inf はその要素だけ捨てる
        /// - 範囲外は丸めて Clamped にする
        /// lowerDeg/upperDeg は関節表の並びで、ドライブ側の範囲（度）。signs も同じ並び。
        /// </summary>
        public static QuadrupedCommandStatus ParseCommand(string[] names, double[] positions,
            int[] signs, float[] lowerDeg, float[] upperDeg, List<QuadrupedJointTarget> result)
        {
            result.Clear();
            if (names == null || names.Length == 0) return QuadrupedCommandStatus.Empty;
            if (positions == null || positions.Length != names.Length) return QuadrupedCommandStatus.LengthMismatch;
            var seen = new HashSet<string>();
            foreach (var n in names)
                if (!seen.Add(n ?? "")) return QuadrupedCommandStatus.DuplicateName;
            for (int i = 0; i < names.Length; i++)
            {
                var t = new QuadrupedJointTarget { name = names[i], index = IndexOf(names[i]), requestedRad = positions[i] };
                if (t.index < 0) { t.status = QuadrupedTargetStatus.UnknownJoint; result.Add(t); continue; }
                if (double.IsNaN(positions[i]) || double.IsInfinity(positions[i])) { t.status = QuadrupedTargetStatus.NotFinite; result.Add(t); continue; }
                t.targetDeg = ToDriveTargetDeg(positions[i], signs[t.index], lowerDeg[t.index], upperDeg[t.index], out bool clamped);
                t.status = clamped ? QuadrupedTargetStatus.Clamped : QuadrupedTargetStatus.Ok;
                result.Add(t);
            }
            return QuadrupedCommandStatus.Ok;
        }

        /// <summary>目標として使える要素（Ok か Clamped）が 1 つ以上あるか。指令の途切れの判定は、これが true のときだけ時刻を更新する。</summary>
        public static bool HasUsableTarget(List<QuadrupedJointTarget> parsed)
        {
            foreach (var t in parsed)
                if (t.status == QuadrupedTargetStatus.Ok || t.status == QuadrupedTargetStatus.Clamped) return true;
            return false;
        }

        /// <summary>指令が途切れたか。timeout が 0 以下なら判定しない。まだ 1 通も来ていない（lastCmdTime &lt; 0）なら false。</summary>
        public static bool IsTimedOut(float now, float lastCmdTime, float timeout)
        {
            return timeout > 0f && lastCmdTime >= 0f && now - lastCmdTime > timeout;
        }

        /// <summary>途切れたときのドライブの目標 [deg]。Hold は今の位置（jointPosition はドライブ側の rad）、KeepLastTarget は最後の目標。</summary>
        public static float TimeoutTargetDeg(QuadrupedTimeoutBehavior behavior, float lastTargetDeg, double currentDriveRad)
        {
            if (behavior == QuadrupedTimeoutBehavior.Hold && !double.IsNaN(currentDriveRad) && !double.IsInfinity(currentDriveRad))
                return RadToDeg(currentDriveRad);
            return lastTargetDeg;
        }

        /// <summary>時刻 [s] を builtin_interfaces/Time の (sec, nanosec) にする。負の値は 0 にする。</summary>
        public static void ToRosTime(double seconds, out int sec, out uint nanosec)
        {
            if (!(seconds > 0)) { sec = 0; nanosec = 0; return; }
            double whole = Math.Floor(seconds);
            long ns = (long)Math.Round((seconds - whole) * 1e9);
            if (ns >= 1000000000L) { whole += 1; ns -= 1000000000L; }
            sec = (int)whole;
            nanosec = (uint)ns;
        }

        /// <summary>publish 周期 [Hz] と物理ステップ [s] から、何ステップごとに出すかを決める（最低 1）。</summary>
        public static int StepsPerPublish(double rateHz, double fixedDt)
        {
            if (!(rateHz > 0) || !(fixedDt > 0)) return 1;
            int n = (int)Math.Round(1.0 / (rateHz * fixedDt));
            return n < 1 ? 1 : n;
        }

        /// <summary>トピック名に名前空間の接頭辞を付ける（空なら付けない）。"/arm" + "/joint_states" → "/arm/joint_states"。</summary>
        public static string ResolveTopic(string ns, string topic)
        {
            topic = string.IsNullOrEmpty(topic) ? "" : topic.Trim();
            if (!topic.StartsWith("/")) topic = "/" + topic;
            if (string.IsNullOrEmpty(ns)) return topic;
            ns = ns.Trim().TrimEnd('/');
            if (ns.Length == 0) return topic;
            if (!ns.StartsWith("/")) ns = "/" + ns;
            return ns + topic;
        }
    }
}
