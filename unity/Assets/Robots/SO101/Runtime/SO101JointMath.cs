// SO-101 の関節指令・状態まわりの計算部（送受信や UnityEngine に依存しない）。
// 単位: ROS 側は rad / rad/s、ArticulationDrive の target・lowerLimit・upperLimit は度。
// 変換はこのファイルに集め、EditMode テスト（Tests/Editor）で確かめる。
using System;
using System.Collections.Generic;

namespace Robots.SO101
{
    /// <summary>1 関節ぶんの指令を検証した結果。</summary>
    public enum SO101TargetStatus { Ok, Clamped, UnknownJoint, NotFinite }

    /// <summary>JointState の指令 1 通を検証した結果。Ok 以外はメッセージごと捨てる。</summary>
    public enum SO101CommandStatus { Ok, Empty, LengthMismatch, DuplicateName }

    /// <summary>指令が途切れたときの動作。Hold: 途切れた時点の位置を目標にする／KeepLastTarget: 最後の目標のまま。</summary>
    public enum SO101TimeoutBehavior { Hold, KeepLastTarget }

    /// <summary>Setup メニューが timeoutBehavior をどうするか。</summary>
    public enum SO101SetupAction { AlreadySet, Overwrite, KeepExplicit }

    public struct SO101JointTarget
    {
        public string name;
        public int index;            // 関節表の並び（SO101JointMath.JointNames の添字）
        public double requestedRad;  // 受け取った値
        public float targetDeg;      // ドライブに入れる値（符号と制限を反映済み）
        public SO101TargetStatus status;
    }

    /// <summary>timeoutBehavior の既定値と、Setup メニューでの書き換えの判定。</summary>
    public static class SO101TimeoutPolicy
    {
        /// <summary>コンポーネントを付けたときの既定値。</summary>
        public const SO101TimeoutBehavior ComponentDefault = SO101TimeoutBehavior.Hold;

        /// <summary>アームの Prefab に Setup メニューが入れる値。</summary>
        public const SO101TimeoutBehavior ArmSetupValue = SO101TimeoutBehavior.KeepLastTarget;

        /// <summary>
        /// 意図して設定された値か。コンポーネントの timeoutBehaviorExplicit が true、または Prefab のインスタンスでこの欄を上書きしている。
        /// Hold が「既定値のまま」なのか「意図して選んだ」のかは、値だけでは区別できないので、この印で区別する。
        /// </summary>
        public static bool IsExplicit(bool explicitFlagOnComponent, bool overriddenInPrefabInstance)
        {
            return explicitFlagOnComponent || overriddenInPrefabInstance;
        }

        /// <summary>
        /// current: 今の値。explicitlySet: 意図して設定された値か（シーン上の Prefab インスタンスで、この欄を上書きしている場合など）。
        /// force: 意図した設定も書き換える。
        /// 既定値のままなら Overwrite、意図した設定は force がなければ KeepExplicit、すでに ArmSetupValue なら AlreadySet。
        /// </summary>
        public static SO101SetupAction Decide(SO101TimeoutBehavior current, bool explicitlySet, bool force)
        {
            if (current == ArmSetupValue) return SO101SetupAction.AlreadySet;
            if (force) return SO101SetupAction.Overwrite;
            if (explicitlySet) return SO101SetupAction.KeepExplicit;
            return current == ComponentDefault ? SO101SetupAction.Overwrite : SO101SetupAction.KeepExplicit;
        }
    }

    public static class SO101JointMath
    {
        public const double Rad2Deg = 180.0 / Math.PI;
        public const double Deg2Rad = Math.PI / 180.0;

        static readonly string[] s_JointNames =
            { "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper" };

        /// <summary>URDF（so101_new_calib.urdf, SO-ARM100 a758567）の可動関節。この順で /joint_states に出す。呼ぶたびに新しい配列を返す。</summary>
        public static string[] JointNames => (string[])s_JointNames.Clone();

        public static int JointCount => s_JointNames.Length;

        public static string JointName(int index) { return s_JointNames[index]; }

        /// <summary>URDF の limit [rad]。</summary>
        public static readonly double[] LowerRad = { -1.91986, -1.74533, -1.69, -1.65806, -2.74385, -0.174533 };
        public static readonly double[] UpperRad = { 1.91986, 1.74533, 1.69, 1.65806, 2.84121, 1.74533 };

        /// <summary>URDF の子リンク名（URDF Importer はこの名前の GameObject に ArticulationBody を付ける）。</summary>
        public static readonly string[] ChildLinks =
            { "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link", "moving_jaw_so101_v1_link" };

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
        /// ROS の目標 [rad] をドライブの目標 [deg] にする。sign は URDF と Unity の回転の向きの対応（+1 か -1。関節ごとに Play で確かめて決める）。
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
        public static SO101CommandStatus ParseCommand(string[] names, double[] positions,
            int[] signs, float[] lowerDeg, float[] upperDeg, List<SO101JointTarget> result)
        {
            result.Clear();
            if (names == null || names.Length == 0) return SO101CommandStatus.Empty;
            if (positions == null || positions.Length != names.Length) return SO101CommandStatus.LengthMismatch;
            var seen = new HashSet<string>();
            foreach (var n in names)
                if (!seen.Add(n ?? "")) return SO101CommandStatus.DuplicateName;
            for (int i = 0; i < names.Length; i++)
            {
                var t = new SO101JointTarget { name = names[i], index = IndexOf(names[i]), requestedRad = positions[i] };
                if (t.index < 0) { t.status = SO101TargetStatus.UnknownJoint; result.Add(t); continue; }
                if (double.IsNaN(positions[i]) || double.IsInfinity(positions[i])) { t.status = SO101TargetStatus.NotFinite; result.Add(t); continue; }
                t.targetDeg = ToDriveTargetDeg(positions[i], signs[t.index], lowerDeg[t.index], upperDeg[t.index], out bool clamped);
                t.status = clamped ? SO101TargetStatus.Clamped : SO101TargetStatus.Ok;
                result.Add(t);
            }
            return SO101CommandStatus.Ok;
        }

        /// <summary>目標として使える要素（Ok か Clamped）が 1 つ以上あるか。指令の途切れの判定は、これが true のときだけ時刻を更新する。</summary>
        public static bool HasUsableTarget(List<SO101JointTarget> parsed)
        {
            foreach (var t in parsed)
                if (t.status == SO101TargetStatus.Ok || t.status == SO101TargetStatus.Clamped) return true;
            return false;
        }

        /// <summary>指令が途切れたか。timeout が 0 以下なら判定しない。まだ 1 通も来ていない（lastCmdTime &lt; 0）なら false。</summary>
        public static bool IsTimedOut(float now, float lastCmdTime, float timeout)
        {
            return timeout > 0f && lastCmdTime >= 0f && now - lastCmdTime > timeout;
        }

        /// <summary>途切れたときのドライブの目標 [deg]。Hold は今の位置（jointPosition はドライブ側の rad）、KeepLastTarget は最後の目標。</summary>
        public static float TimeoutTargetDeg(SO101TimeoutBehavior behavior, float lastTargetDeg, double currentDriveRad)
        {
            if (behavior == SO101TimeoutBehavior.Hold && !double.IsNaN(currentDriveRad) && !double.IsInfinity(currentDriveRad))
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
