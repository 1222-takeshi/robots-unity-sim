// 取り込んだ Prefab の ArticulationBody と、Setup メニューで付けた部品を確かめる（読むだけ。何も変えない）。
//   メニュー: Robots/SO101/4. Check articulation (read-only)
//   batchmode: Unity -batchmode -quit -projectPath unity -executeMethod Robots.SO101.Editor.Setup.SO101ArticulationCheck.Run
// 結果は <リポジトリ>/eval/so101_articulation_check.txt に「OK」「NG」「INFO」の行で書く。終了コードは NG が 0 なら 0、あれば 1。
// 見ること:
//   - 動く関節（FixedJoint 以外）がちょうど 6 つで、すべて RevoluteJoint・LimitedMotion、名前が関節表と一致する
//   - 可動範囲（xDrive の下限・上限）が関節表（SO101JointMath.LowerRad/UpperRad）と ±0.1° 以内
//   - ドライブの設定（Config/SO101DriveConfig.asset の stiffness・damping・forceLimit が正）と、SO101Arm.driveConfig が入っていること
//   - ルートの ArticulationBody（base_link）が Immovable
//   - gripper_frame_link の質量と慣性テンソルが 0 でも不正でもない（質量 1e-6 kg 以上、慣性は正の有限値で三角不等式を満たす）
//   - Setup で付ける部品（SO101Arm、SO101JointCommandSubscriber、SO101JointStatePublisher）があり、
//     URDF Importer の Controller・FKRobot・JointControl が外れている
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEngine;

namespace Robots.SO101.Editor.Setup
{
    public static class SO101ArticulationCheck
    {
        public const string ResultFileName = "so101_articulation_check.txt";
        const double LimitTolDeg = 0.1;
        const float MinMass = 1e-6f;
        const string TipLink = "gripper_frame_link";

        [MenuItem("Robots/SO101/4. Check articulation (read-only)")]
        public static void Run()
        {
            var sb = new StringBuilder();
            int ng = Check(sb);
            var summary = $"SO101 articulation check: {(ng == 0 ? "PASS" : "FAIL")}（NG {ng}）";
            sb.AppendLine("[SO101] " + summary);
            Debug.Log("[SO101] " + summary);
            try
            {
                var dir = Path.Combine(Path.GetFullPath(Path.Combine(Application.dataPath, "..", "..")), "eval");
                Directory.CreateDirectory(dir);
                var file = Path.Combine(dir, ResultFileName);
                File.WriteAllText(file, $"# {DateTime.Now:yyyy-MM-dd HH:mm:ss zzz} Unity {Application.unityVersion}\n" + sb);
                Debug.Log("[SO101] 結果ファイル: " + file);
            }
            catch (Exception e) { Debug.LogWarning("[SO101] 結果ファイルを書けません: " + e.Message); }
            if (Application.isBatchMode) EditorApplication.Exit(ng == 0 ? 0 : 1);
        }

        static void Line(StringBuilder sb, string tag, string s)
        {
            var l = $"[SO101] {tag} {s}";
            sb.AppendLine(l);
            if (tag == "NG") Debug.LogWarning(l); else Debug.Log(l);
        }

        static bool Finite(float v) { return !float.IsNaN(v) && !float.IsInfinity(v); }

        /// <summary>確認の本体。NG の数を返す。</summary>
        public static int Check(StringBuilder sb)
        {
            int ng = 0;
            Action<bool, string> chk = (cond, s) => { if (cond) Line(sb, "OK", s); else { ng++; Line(sb, "NG", s); } };

            if (!File.Exists(SO101RuntimeSetup.PrefabPath)) { Line(sb, "NG", $"Prefab がありません: {SO101RuntimeSetup.PrefabPath}"); return 1; }
            var root = PrefabUtility.LoadPrefabContents(SO101RuntimeSetup.PrefabPath);
            try
            {
                var bodies = root.GetComponentsInChildren<ArticulationBody>(true);
                chk(bodies.Length > 0, $"ArticulationBody {bodies.Length} 個");

                // 動く関節（FixedJoint 以外）は 6 つで、すべて revolute
                var movable = bodies.Where(b => b.jointType != ArticulationJointType.FixedJoint).ToList();
                chk(movable.Count == SO101JointMath.JointCount && movable.All(b => b.jointType == ArticulationJointType.RevoluteJoint),
                    $"動く関節 {movable.Count} 個（期待 {SO101JointMath.JointCount}、すべて RevoluteJoint）: {string.Join(", ", movable.Select(b => b.name + "/" + b.jointType))}");

                // 名前の対応（SO101JointMap は UrdfJoint.jointName、なければ子リンク名で引く）
                var config = AssetDatabase.LoadAssetAtPath<SO101DriveConfig>(SO101RuntimeSetup.ConfigPath);
                var map = SO101JointMap.Build(root.transform, config);
                chk(map.Complete, map.Complete ? "6 関節の名前が関節表と一致（" + string.Join(", ", SO101JointMath.JointNames) + "）"
                                                : "見つからない関節: " + string.Join(", ", map.missing));
                var mapped = map.bodies.Where(b => b != null).Distinct().ToList();
                chk(mapped.Count == SO101JointMath.JointCount && mapped.All(b => movable.Contains(b)),
                    $"名前で引いた ArticulationBody {mapped.Count} 個が、動く関節と同じ集合");

                // 可動範囲（度）
                for (int i = 0; i < SO101JointMath.JointCount; i++)
                {
                    var ab = map.bodies[i];
                    if (ab == null) continue;
                    var d = ab.xDrive;
                    double lo = SO101JointMath.LowerRad[i] * SO101JointMath.Rad2Deg, hi = SO101JointMath.UpperRad[i] * SO101JointMath.Rad2Deg;
                    bool ok = Math.Abs(d.lowerLimit - lo) <= LimitTolDeg && Math.Abs(d.upperLimit - hi) <= LimitTolDeg && ab.twistLock == ArticulationDofLock.LimitedMotion;
                    chk(ok, string.Format(CultureInfo.InvariantCulture, "{0}: {1}、範囲 {2:F2}〜{3:F2}°（表 {4:F2}〜{5:F2}°、許容 ±{6}°）、prefab の stiffness {7} / damping {8} / forceLimit {9}",
                        SO101JointMath.JointName(i), ab.twistLock, d.lowerLimit, d.upperLimit, lo, hi, LimitTolDeg, d.stiffness, d.damping, d.forceLimit));
                }

                // ドライブの設定（Start で ApplyDrives が ArticulationBody に書く値）
                chk(config != null, config != null ? $"ドライブ設定 {SO101RuntimeSetup.ConfigPath}" : $"ドライブ設定がありません: {SO101RuntimeSetup.ConfigPath}");
                if (config != null)
                    for (int i = 0; i < SO101JointMath.JointCount; i++)
                    {
                        var jd = config.Find(SO101JointMath.JointName(i));
                        bool ok = jd != null && jd.stiffness > 0f && jd.damping > 0f && jd.forceLimit > 0f && (jd.sign == 1 || jd.sign == -1);
                        chk(ok, jd == null ? $"{SO101JointMath.JointName(i)}: ドライブ設定なし"
                            : string.Format(CultureInfo.InvariantCulture, "{0}: stiffness {1} / damping {2} / forceLimit {3} / sign {4}（stiffness・damping・forceLimit は正）",
                                jd.jointName, jd.stiffness, jd.damping, jd.forceLimit, jd.sign));
                    }

                // ルートは固定
                var rootBody = bodies.FirstOrDefault(b => b.transform.parent == root.transform) ?? bodies.FirstOrDefault();
                chk(rootBody != null && rootBody.immovable, rootBody == null ? "ルートの ArticulationBody がありません" : $"{rootBody.name} の Immovable = {rootBody.immovable}");

                // gripper_frame_link の質量と慣性（URDF では質量 1e-9、慣性 0）
                var tip = bodies.FirstOrDefault(b => b.name == TipLink);
                if (tip == null) chk(false, $"{TipLink} の ArticulationBody がありません");
                else
                {
                    var t = tip.inertiaTensor;
                    chk(Finite(tip.mass) && tip.mass >= MinMass, string.Format(CultureInfo.InvariantCulture, "{0} の質量 {1:G3} kg（{2:G3} kg 以上）", TipLink, tip.mass, MinMass));
                    bool positive = Finite(t.x) && Finite(t.y) && Finite(t.z) && t.x > 0f && t.y > 0f && t.z > 0f;
                    // 主慣性モーメントは三角不等式（a + b ≥ c）を満たす。満たさない値は物理的にありえず、PhysX が不安定になる
                    bool triangle = positive && t.x + t.y >= t.z && t.y + t.z >= t.x && t.x + t.z >= t.y;
                    chk(positive && triangle, string.Format(CultureInfo.InvariantCulture, "{0} の慣性テンソル ({1:G3}, {2:G3}, {3:G3})、automatic={4}（すべて正で三角不等式を満たす）",
                        TipLink, t.x, t.y, t.z, tip.automaticInertiaTensor));
                }

                // Setup で付ける部品と、外すもの
                chk(root.GetComponent<SO101Arm>() != null, "SO101Arm が付いている");
                var arm = root.GetComponent<SO101Arm>();
                chk(arm != null && arm.driveConfig != null, "SO101Arm.driveConfig が入っている");
                chk(root.GetComponent<SO101JointCommandSubscriber>() != null, "SO101JointCommandSubscriber が付いている");
                chk(root.GetComponent<SO101JointStatePublisher>() != null, "SO101JointStatePublisher が付いている");
                var sub = root.GetComponent<SO101JointCommandSubscriber>();
                if (sub != null)
                    Line(sb, "INFO", $"timeoutBehavior = {sub.timeoutBehavior}、timeoutBehaviorExplicit = {sub.timeoutBehaviorExplicit}");
#if SO101_URDF_IMPORTER
                int leftover = root.GetComponentsInChildren<JointControl>(true).Length
                             + root.GetComponentsInChildren<Unity.Robotics.UrdfImporter.Control.FKRobot>(true).Length
                             + root.GetComponentsInChildren<Unity.Robotics.UrdfImporter.Control.Controller>(true).Length;
                chk(leftover == 0, $"URDF Importer の Controller・FKRobot・JointControl が外れている（残り {leftover} 個）");
#endif
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
            return ng;
        }
    }
}
