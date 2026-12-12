// 個体プロファイル（docs/sim2real/parameter_profiles.md §6）の解決と読み込み。
// 層は コード既定値 < 型式既定ファイル < 個体プロファイル の順で重ね（後が勝つ）、
// SO-101 の Unity 側が使う有効値を確定する。
// 解決の対象は関節ごとの drive 特性（stiffness / damping / force_limit_nm /
// joint_friction / angular_damping / sign）と、サーボ指令特性（servo.goal_speed /
// goal_acc）。関節範囲と ticks 換算の量は較正 YAML が正で、ここには複製しない（§6.3）。
// ROS 側（so101_hardware/profile.py）と同じ入力からは同じ有効値・同じ
// 正規化ダンプ・同じハッシュが得られる（設計書 §8）。
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text;

namespace Robots.SO101
{
    /// <summary>1 関節ぶんのドライブ特性（プロファイル解決後の値）。</summary>
    public struct SO101DriveParameters
    {
        public float Stiffness;
        public float Damping;
        public float ForceLimitNm;
        public float JointFriction;
        public float AngularDamping;
        public int Sign;

        /// <summary>SO101JointDrive（コード既定）から作る。</summary>
        public static SO101DriveParameters FromJointDrive(SO101JointDrive drive)
        {
            return new SO101DriveParameters
            {
                Stiffness = drive.stiffness,
                Damping = drive.damping,
                ForceLimitNm = drive.forceLimit,
                JointFriction = drive.jointFriction,
                AngularDamping = drive.angularDamping,
                Sign = drive.sign,
            };
        }

        /// <summary>SO101JointDrive へ書き戻す。</summary>
        public void WriteTo(SO101JointDrive drive)
        {
            drive.stiffness = Stiffness;
            drive.damping = Damping;
            drive.forceLimit = ForceLimitNm;
            drive.jointFriction = JointFriction;
            drive.angularDamping = AngularDamping;
            drive.sign = Sign;
        }

        public bool TryValidate(string label, out string error)
        {
            // 範囲の流儀は SO101DriveConfig.OnValidate（0 以上への切り詰め）と対。
            if (!IsFinite(Stiffness) || Stiffness < 0f) { error = label + "の stiffness が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(Damping) || Damping < 0f) { error = label + "の damping が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(ForceLimitNm) || ForceLimitNm < 0f) { error = label + "の force_limit_nm が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(JointFriction) || JointFriction < 0f) { error = label + "の joint_friction が 0 以上の有限値ではありません"; return false; }
            if (!IsFinite(AngularDamping) || AngularDamping < 0f) { error = label + "の angular_damping が 0 以上の有限値ではありません"; return false; }
            if (Sign != 1 && Sign != -1) { error = label + "の sign が +1 または -1 ではありません"; return false; }
            error = null;
            return true;
        }

        static bool IsFinite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }
    }

    /// <summary>層を解決した後の有効値一式。</summary>
    public sealed class SO101ResolvedProfile
    {
        public string Robot { get; internal set; }
        public string Unit { get; internal set; }
        public int SchemaVersion { get; internal set; }
        /// <summary>関節名 → drive 特性。並びは SO101JointMath.JointNames の順。</summary>
        public IReadOnlyDictionary<string, SO101DriveParameters> Drives { get; internal set; }
        public int GoalSpeed { get; internal set; }
        public int GoalAcc { get; internal set; }
        public IReadOnlyList<string> Warnings { get; internal set; } = new List<string>();

        /// <summary>解決済み有効値の正規化ダンプ（key=value を schema の並び順で改行連結）。
        /// ROS 側（so101_hardware/profile.py の canonical_dump）と一致させる。</summary>
        public string CanonicalDump()
        {
            var lines = new List<string>
            {
                "profile.robot=" + Robot,
                "profile.unit=" + Unit,
                "profile.schema_version=" + SchemaVersion.ToString(CultureInfo.InvariantCulture),
            };
            for (int i = 0; i < SO101JointMath.JointCount; i++)
            {
                string name = SO101JointMath.JointName(i);
                var d = Drives[name];
                string prefix = "joints." + name + ".drive.";
                lines.Add(prefix + "stiffness=" + Format(d.Stiffness));
                lines.Add(prefix + "damping=" + Format(d.Damping));
                lines.Add(prefix + "force_limit_nm=" + Format(d.ForceLimitNm));
                lines.Add(prefix + "joint_friction=" + Format(d.JointFriction));
                lines.Add(prefix + "angular_damping=" + Format(d.AngularDamping));
                lines.Add(prefix + "sign=" + d.Sign.ToString(CultureInfo.InvariantCulture));
            }
            lines.Add("servo.goal_speed=" + GoalSpeed.ToString(CultureInfo.InvariantCulture));
            lines.Add("servo.goal_acc=" + GoalAcc.ToString(CultureInfo.InvariantCulture));
            return string.Join("\n", lines);
        }

        /// <summary>解決済みプロファイルの同一性確認用ハッシュ（正規化ダンプの SHA-256 先頭 12 桁）。
        /// sim と実機で同じプロファイルが解決されたかを後から照合するために使う。</summary>
        public string ComputeHash()
        {
            using (var sha = SHA256.Create())
            {
                byte[] hash = sha.ComputeHash(Encoding.UTF8.GetBytes(CanonicalDump()));
                var sb = new StringBuilder();
                for (int i = 0; i < 6; i++) sb.Append(hash[i].ToString("x2", CultureInfo.InvariantCulture));
                return sb.ToString();
            }
        }

        static string Format(float value)
        {
            return value.ToString("R", CultureInfo.InvariantCulture);
        }
    }

    public static class SO101ProfileResolver
    {
        public const string RobotName = "so101";
        public const int SupportedSchemaVersion = 1;

        // サーボ指令特性の上限はレジスタの上限そのもの（so101_hardware/protocol.py の
        // GOAL_SPEED_MAX / GOAL_ACC_MAX。sts3215.py のコンストラクタ検証と同じ条件）。
        public const int GoalSpeedMax = 3400;
        public const int GoalAccMax = 254;

        // コード既定値（sts3215.py のコンストラクタ既定と同値）。
        public const int DefaultGoalSpeed = 1000;
        public const int DefaultGoalAcc = 50;

        // schema として知っている葉キー（ドット区切り）。これ以外は警告して無視する。
        static readonly HashSet<string> KnownKeys = BuildKnownKeys();

        static HashSet<string> BuildKnownKeys()
        {
            var keys = new HashSet<string>
            {
                "profile.robot", "profile.unit", "profile.schema_version",
                "servo.goal_speed", "servo.goal_acc",
            };
            for (int i = 0; i < SO101JointMath.JointCount; i++)
            {
                string prefix = "joints." + SO101JointMath.JointName(i) + ".drive.";
                keys.Add(prefix + "stiffness");
                keys.Add(prefix + "damping");
                keys.Add(prefix + "force_limit_nm");
                keys.Add(prefix + "joint_friction");
                keys.Add(prefix + "angular_damping");
                keys.Add(prefix + "sign");
            }
            return keys;
        }

        /// <summary>型式既定と個体プロファイル（どちらも null 可 = その層なし）を
        /// コード既定値の上に重ねて有効値を確定する。</summary>
        public static bool TryResolve(
            IReadOnlyDictionary<string, object> typeDefaultRoot,
            IReadOnlyDictionary<string, object> unitRoot,
            out SO101ResolvedProfile resolved,
            out string error)
        {
            resolved = null;
            error = null;

            // コード既定値は SO101DriveConfig の既定（CreateDefaultJoints）が正。
            var drives = new Dictionary<string, SO101DriveParameters>();
            foreach (var joint in SO101DriveConfig.CreateDefaultJoints())
                drives[joint.jointName] = SO101DriveParameters.FromJointDrive(joint);
            int goalSpeed = DefaultGoalSpeed;
            int goalAcc = DefaultGoalAcc;
            string robot = RobotName;
            string unit = "default";
            int schemaVersion = SupportedSchemaVersion;
            var warnings = new List<string>();

            foreach (var layer in new[] { typeDefaultRoot, unitRoot })
            {
                if (layer == null) continue;
                if (!TryParametersMap(layer, out var parameters, out error)) return false;
                if (!TryApplyLayer(parameters, ref robot, ref unit, ref schemaVersion,
                        drives, ref goalSpeed, ref goalAcc, warnings, out error))
                    return false;
            }

            for (int i = 0; i < SO101JointMath.JointCount; i++)
            {
                string name = SO101JointMath.JointName(i);
                if (!drives[name].TryValidate("joints." + name + ".drive", out error)) return false;
            }
            if (goalSpeed < 0 || goalSpeed > GoalSpeedMax)
            { error = $"servo.goal_speed が 0 以上 {GoalSpeedMax} 以下の整数ではありません: {goalSpeed}"; return false; }
            if (goalAcc < 0 || goalAcc > GoalAccMax)
            { error = $"servo.goal_acc が 0 以上 {GoalAccMax} 以下の整数ではありません: {goalAcc}"; return false; }

            resolved = new SO101ResolvedProfile
            {
                Robot = robot,
                Unit = unit,
                SchemaVersion = schemaVersion,
                Drives = drives,
                GoalSpeed = goalSpeed,
                GoalAcc = goalAcc,
                Warnings = warnings,
            };
            return true;
        }

        static bool TryApplyLayer(
            Dictionary<string, object> parameters,
            ref string robot, ref string unit, ref int schemaVersion,
            Dictionary<string, SO101DriveParameters> drives,
            ref int goalSpeed, ref int goalAcc,
            List<string> warnings, out string error)
        {
            error = null;

            // profile 節は必須（設計 §4）。robot と schema_version で読み手との取り違えを防ぐ。
            if (!TryGetMap(parameters, "profile", out var profile))
            { error = "profile 節がありません"; return false; }
            if (!TryGetLeaf(profile, "robot", out string robotValue))
            { error = "profile.robot がありません"; return false; }
            if (robotValue != RobotName)
            { error = $"profile.robot が {RobotName} ではありません: {robotValue}"; return false; }
            robot = robotValue;
            if (!TryGetLeaf(profile, "unit", out string unitValue) || unitValue.Length == 0)
            { error = "profile.unit がありません"; return false; }
            unit = unitValue;
            if (!TryGetLeaf(profile, "schema_version", out string versionValue) ||
                !int.TryParse(versionValue, NumberStyles.Integer, CultureInfo.InvariantCulture, out int version))
            { error = "profile.schema_version が整数ではありません"; return false; }
            if (version != SupportedSchemaVersion)
            { error = $"未対応の schema_version です: {version}（対応は {SupportedSchemaVersion}）"; return false; }
            schemaVersion = version;

            CollectUnknownKeys(parameters, "", warnings);

            for (int i = 0; i < SO101JointMath.JointCount; i++)
            {
                string name = SO101JointMath.JointName(i);
                if (!TryReadDrive(parameters, name, drives, out error)) return false;
            }
            if (!TryReadInt(parameters, "servo.goal_speed", ref goalSpeed, out error)) return false;
            if (!TryReadInt(parameters, "servo.goal_acc", ref goalAcc, out error)) return false;
            return true;
        }

        static bool TryReadDrive(
            Dictionary<string, object> parameters, string jointName,
            Dictionary<string, SO101DriveParameters> drives, out string error)
        {
            error = null;
            string prefix = "joints." + jointName + ".drive";
            var drive = drives[jointName];
            float stiffness = drive.Stiffness;
            float damping = drive.Damping;
            float forceLimit = drive.ForceLimitNm;
            float jointFriction = drive.JointFriction;
            float angularDamping = drive.AngularDamping;
            int sign = drive.Sign;
            if (!TryReadDouble(parameters, prefix + ".stiffness", ref stiffness, out error)) return false;
            if (!TryReadDouble(parameters, prefix + ".damping", ref damping, out error)) return false;
            if (!TryReadDouble(parameters, prefix + ".force_limit_nm", ref forceLimit, out error)) return false;
            if (!TryReadDouble(parameters, prefix + ".joint_friction", ref jointFriction, out error)) return false;
            if (!TryReadDouble(parameters, prefix + ".angular_damping", ref angularDamping, out error)) return false;
            if (!TryReadInt(parameters, prefix + ".sign", ref sign, out error)) return false;
            drives[jointName] = new SO101DriveParameters
            {
                Stiffness = stiffness,
                Damping = damping,
                ForceLimitNm = forceLimit,
                JointFriction = jointFriction,
                AngularDamping = angularDamping,
                Sign = sign,
            };
            return true;
        }

        /// <summary>ドット区切りのパスで葉を引き、あれば整数として読む（小数部がある値は弾く）。
        /// 葉が無い場合は現在値を保つ（層の sparse な上書き）。</summary>
        static bool TryReadInt(
            Dictionary<string, object> parameters, string dottedPath,
            ref int target, out string error)
        {
            error = null;
            float asFloat = target;
            float before = asFloat;
            if (!TryReadDouble(parameters, dottedPath, ref asFloat, out error)) return false;
            if (asFloat != before)
            {
                if (asFloat != Math.Floor(asFloat) || asFloat > int.MaxValue || asFloat < int.MinValue)
                { error = dottedPath + " が整数ではありません: " + asFloat; return false; }
                target = (int)asFloat;
            }
            return true;
        }

        /// <summary>ドット区切りのパスで葉を引き、あれば有限な double として読む。
        /// 葉が無い場合は現在値を保つ（層の sparse な上書き）。</summary>
        static bool TryReadDouble(
            Dictionary<string, object> parameters, string dottedPath,
            ref float target, out string error)
        {
            error = null;
            object node = parameters;
            foreach (string part in dottedPath.Split('.'))
            {
                if (!(node is Dictionary<string, object> map)) { return true; }
                if (!map.TryGetValue(part, out node)) { return true; }
            }
            if (!(node is string leaf))
            { error = dottedPath + " がスカラー値ではありません"; return false; }
            if (!double.TryParse(leaf, NumberStyles.Float, CultureInfo.InvariantCulture, out double value) ||
                double.IsNaN(value) || double.IsInfinity(value))
            { error = dottedPath + " が有限な数値ではありません: " + leaf; return false; }
            target = (float)value;
            return true;
        }

        static void CollectUnknownKeys(Dictionary<string, object> map, string prefix, List<string> warnings)
        {
            foreach (var kv in map)
            {
                string path = prefix.Length == 0 ? kv.Key : prefix + "." + kv.Key;
                if (kv.Value is Dictionary<string, object> child)
                    CollectUnknownKeys(child, path, warnings);
                else if (!KnownKeys.Contains(path))
                    warnings.Add("未知のキー " + path + " は無視します");
            }
        }

        /// <summary>トップレベルのノード名（/**）の下の ros__parameters を辿る。</summary>
        static bool TryParametersMap(
            IReadOnlyDictionary<string, object> root,
            out Dictionary<string, object> parameters, out string error)
        {
            parameters = null;
            error = null;
            if (root.Count == 0) { error = "プロファイルが空です"; return false; }
            foreach (var kv in root)
            {
                if (kv.Value is Dictionary<string, object> nodeMap &&
                    nodeMap.TryGetValue("ros__parameters", out object p) &&
                    p is Dictionary<string, object> found)
                {
                    parameters = found;
                    return true;
                }
            }
            error = "ros__parameters が見つかりません（ROS 2 パラメータ YAML の形が必要です）";
            return false;
        }

        static bool TryGetMap(Dictionary<string, object> map, string key, out Dictionary<string, object> child)
        {
            child = null;
            return map.TryGetValue(key, out object value) &&
                   (child = value as Dictionary<string, object>) != null;
        }

        static bool TryGetLeaf(Dictionary<string, object> map, string key, out string leaf)
        {
            leaf = null;
            return map.TryGetValue(key, out object value) && (leaf = value as string) != null;
        }
    }

    /// <summary>プロファイルファイルの読み込み（IO と形式のエラーを分けて返す）。</summary>
    public static class SO101ProfileFile
    {
        public static bool TryLoad(string path, out Dictionary<string, object> root, out string error)
        {
            root = null;
            error = null;
            string text;
            try
            {
                text = File.ReadAllText(path);
            }
            catch (Exception e)
            {
                error = $"プロファイルを読めません: {path}: {e.Message}";
                return false;
            }
            try
            {
                root = SO101ProfileYaml.Parse(text);
            }
            catch (FormatException e)
            {
                error = $"プロファイルの形式が不正です: {path}: {e.Message}";
                return false;
            }
            return true;
        }
    }
}
