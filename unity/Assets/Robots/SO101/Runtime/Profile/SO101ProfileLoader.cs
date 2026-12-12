// 個体プロファイルを読み、解決した有効値を SO101DriveConfig へ適用する（設計書 §7.2）。
// 責務は次の4つに限る：ファイルの読み込みと検証、層の解決、対象への適用、記録。
// 適用は SO101Arm の driveConfig の「実行時コピー」に対して行う：共有アセット
// （Config/SO101DriveConfig.asset）そのものは書き換えない。コピーを arm に
// 差し替えるのは Awake の時点（SO101Arm の Awake より先に動く）で、
// SO101Arm は差し替え後の設定で対応表を作る。
//
// パスの指定（設計 §7.2 の流儀）:
//   - プレーヤー: 起動引数 -profile <path>（個体プロファイル）
//   - Editor: このコンポーネントのシリアライズ項目 unitProfilePath
//   - 未指定なら型式既定のみ。相対パスはカレントディレクトリと、
//     Application.dataPath の祖先（リポジトリルート方向）から探す。
// 読み込み失敗時の扱い（DiffDrive 側と同��決定）:
//   - 指定された個体プロファイルが無い・不正な場合は、エラーを出して止める
//     （既定値で静かに続行しない。実機側の安全側の流儀に合わせる）。
//   - 型式既定が見つからない場合だけ、警告を出してコード既定値で続行する
//     （型式既定の内容はコード既定値と同値に保つため、従来動作は変わらない）。
using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace Robots.SO101
{
    [DefaultExecutionOrder(-500)] // SO101Arm (-50) より前、物理開始より前
    public sealed class SO101ProfileLoader : MonoBehaviour
    {
        /// <summary>型式既定プロファイルのリポジトリ相対パス。</summary>
        public const string DefaultTypeDefaultPath = "profiles/so101/default.yaml";

        [Tooltip("適用先のアーム。未設定なら同じ GameObject、次にシーン内から探す")]
        public SO101Arm arm;

        [Tooltip("型式既定プロファイルのパス（リポジトリ相対または絶対）")]
        public string typeDefaultProfilePath = DefaultTypeDefaultPath;

        [Tooltip("個体プロファイルのパス（任意）。プレーヤーでは -profile が優先する")]
        public string unitProfilePath = "";

        /// <summary>Awake で適用した解決済みプロファイル。未適用なら null。</summary>
        public SO101ResolvedProfile Resolved { get; private set; }
        public bool Applied => Resolved != null;

        void Awake()
        {
            var target = ResolveArm();
            if (target == null)
            {
                Debug.LogError("[SO101] profile loader: SO101Arm が見つかりません", this);
                return;
            }

            string unitPath = unitProfilePath;
            string cliPath = CommandLineProfilePath();
            if (!string.IsNullOrEmpty(cliPath)) unitPath = cliPath;

            if (!TryLoadAndApply(target, unitPath, out string error))
            {
                Debug.LogError("[SO101] profile load failed: " + error, this);
                throw new InvalidOperationException("プロファイルの読み込みに失敗しました: " + error);
            }
        }

        /// <summary>型式既定と個体プロファイル（unitPath、空ならなし）を読み、
        /// 解決した有効値をアームの driveConfig（実行時コピー）へ適用する。
        /// 失敗時は error を返して false。</summary>
        public bool TryLoadAndApply(SO101Arm target, string unitPath, out string error)
        {
            error = null;
            if (target == null) { error = "適用先の SO101Arm がありません"; return false; }

            Dictionary<string, object> typeRoot = null;
            string typeSource = "code-defaults";
            string typeFullPath = FindProfileFile(typeDefaultProfilePath);
            if (typeFullPath != null)
            {
                if (!SO101ProfileFile.TryLoad(typeFullPath, out typeRoot, out error)) return false;
                typeSource = typeFullPath;
            }
            else
            {
                Debug.LogWarning("[SO101] profile: 型式既定が見つからないためコード既定値で続行します: "
                    + typeDefaultProfilePath, this);
            }

            Dictionary<string, object> unitRoot = null;
            string unitSource = "";
            if (!string.IsNullOrEmpty(unitPath))
            {
                string unitFullPath = FindProfileFile(unitPath);
                if (unitFullPath == null)
                { error = "個体プロファイルが見つかりません: " + unitPath; return false; }
                if (!SO101ProfileFile.TryLoad(unitFullPath, out unitRoot, out error)) return false;
                unitSource = unitFullPath;
            }

            if (!SO101ProfileResolver.TryResolve(typeRoot, unitRoot, out var resolved, out error))
                return false;

            // 共有アセットは書き換えず、実行時コピーに適用して差し替える。
            var applied = target.driveConfig != null
                ? Instantiate(target.driveConfig)
                : ScriptableObject.CreateInstance<SO101DriveConfig>();
            ApplyResolved(applied, resolved);
            target.driveConfig = applied;
            Resolved = resolved;

            foreach (string warning in resolved.Warnings)
                Debug.LogWarning("[SO101] profile: " + warning, this);
            Debug.Log(
                $"[SO101] profile robot={resolved.Robot} unit={resolved.Unit} schema={resolved.SchemaVersion} " +
                $"type={typeSource} unitFile={(unitSource.Length == 0 ? "none" : unitSource)} " +
                $"goalSpeed={resolved.GoalSpeed} goalAcc={resolved.GoalAcc} " +
                $"hash={resolved.ComputeHash()}", this);
            return true;
        }

        /// <summary>解決済みプロファイルを SO101DriveConfig へ書き込む。
        /// 関節の対応は jointName で取り、設定に無い関節は既定の並びで補う。</summary>
        public void ApplyResolved(SO101DriveConfig config, SO101ResolvedProfile resolved)
        {
            if (config == null) throw new ArgumentNullException(nameof(config));
            if (resolved == null) throw new ArgumentNullException(nameof(resolved));
            if (config.joints == null) config.joints = SO101DriveConfig.CreateDefaultJoints();

            var joints = new List<SO101JointDrive>(config.joints);
            for (int i = 0; i < SO101JointMath.JointCount; i++)
            {
                string name = SO101JointMath.JointName(i);
                if (!resolved.Drives.TryGetValue(name, out var drive)) continue;
                var entry = joints.Find(j => j != null && j.jointName == name);
                if (entry == null)
                {
                    entry = new SO101JointDrive
                    {
                        jointName = name,
                        childLink = SO101JointMath.ChildLinks[i],
                    };
                    joints.Add(entry);
                }
                drive.WriteTo(entry);
            }
            config.joints = joints.ToArray();
        }

        SO101Arm ResolveArm()
        {
            if (arm != null) return arm;
            var onSelf = GetComponent<SO101Arm>();
            if (onSelf != null) return onSelf;
            return FindObjectOfType<SO101Arm>();
        }

        /// <summary>起動引数 -profile &lt;path&gt;（無ければ null）。</summary>
        public static string CommandLineProfilePath()
        {
            string[] args = Environment.GetCommandLineArgs();
            for (int i = 0; i + 1 < args.Length; i++)
                if (args[i] == "-profile") return args[i + 1];
            return null;
        }

        /// <summary>プロファイルファイルの実在パスを返す。絶対パスはそのまま、
        /// 相対パスはカレントディレクトリ → Application.dataPath の祖先の順に探す
        /// （Editor では unity/Assets の祖先にリポジトリルートがある）。</summary>
        public static string FindProfileFile(string path)
        {
            if (string.IsNullOrEmpty(path)) return null;
            if (Path.IsPathRooted(path)) return File.Exists(path) ? path : null;

            string fromCwd = Path.GetFullPath(path);
            if (File.Exists(fromCwd)) return fromCwd;

            var dir = new DirectoryInfo(Application.dataPath);
            for (int i = 0; i < 8 && dir != null; i++)
            {
                string candidate = Path.Combine(dir.FullName, path);
                if (File.Exists(candidate)) return candidate;
                dir = dir.Parent;
            }
            return null;
        }
    }
}
