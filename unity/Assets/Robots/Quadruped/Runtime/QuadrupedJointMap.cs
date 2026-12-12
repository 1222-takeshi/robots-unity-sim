// URDF の関節名 → ArticulationBody の対応表。
// モデル生成スクリプト（Editor/QuadrupedModelBuilder）が子リンク名と同じ名前の GameObject に
// ArticulationBody を付けるので、その名前で引く。
using System.Collections.Generic;
using UnityEngine;

namespace Robots.Quadruped
{
    public class QuadrupedJointMap
    {
        /// <summary>関節表の並び（QuadrupedJointMath の関節表）。見つからない関節は null。</summary>
        public readonly ArticulationBody[] bodies = new ArticulationBody[QuadrupedJointMath.JointCount];
        public readonly Dictionary<string, ArticulationBody> byName = new Dictionary<string, ArticulationBody>();
        public readonly List<string> missing = new List<string>();

        public bool Complete => missing.Count == 0;

        public static QuadrupedJointMap Build(Transform robotRoot, QuadrupedDriveConfig config)
        {
            var map = new QuadrupedJointMap();
            var bodies = robotRoot.GetComponentsInChildren<ArticulationBody>(true);
            for (int i = 0; i < QuadrupedJointMath.JointCount; i++)
            {
                string jn = QuadrupedJointMath.JointName(i);
                var drive = config != null ? config.Find(jn) : null;
                string link = drive != null && !string.IsNullOrEmpty(drive.childLink) ? drive.childLink : QuadrupedJointMath.ChildLinks[i];
                ArticulationBody found = null;
                foreach (var b in bodies) if (b.name == link) { found = b; break; }
                if (found != null && found.jointType != ArticulationJointType.RevoluteJoint)
                {
                    Debug.LogError($"[Quadruped] {jn} の ArticulationBody が revolute ではありません（{found.jointType}）");
                    found = null;
                }
                map.bodies[i] = found;
                if (found != null) map.byName[jn] = found; else map.missing.Add(jn);
            }
            return map;
        }

        /// <summary>ドライブ設定（stiffness・damping・forceLimit・可動範囲）を ArticulationBody に書き込む。</summary>
        public void ApplyDrives(QuadrupedDriveConfig config)
        {
            if (config == null) return;
            for (int i = 0; i < bodies.Length; i++)
            {
                var ab = bodies[i];
                var jd = config.Find(QuadrupedJointMath.JointName(i));
                if (ab == null || jd == null) continue;
                var d = ab.xDrive;
                d.driveType = config.driveType;
                d.stiffness = jd.stiffness;
                d.damping = jd.damping;
                d.forceLimit = jd.forceLimit;
                // 可動範囲は URDF の値から、sign を反映して入れる（sign = -1 なら上下が入れ替わる）。
                // URDF の limit を変えたときは、関節表（QuadrupedJointMath）と ROS 側の関節名・範囲も合わせて変える。
                QuadrupedJointMath.DriveLimitsDeg(i, Sign(i, config), out d.lowerLimit, out d.upperLimit);
                ab.xDrive = d;
                ab.jointFriction = jd.jointFriction;
                ab.angularDamping = jd.angularDamping;
                if (config.solverIterations > 0) ab.solverIterations = config.solverIterations;
                if (config.solverVelocityIterations > 0) ab.solverVelocityIterations = config.solverVelocityIterations;
            }
        }

        public int Sign(int index, QuadrupedDriveConfig config)
        {
            var jd = config != null ? config.Find(QuadrupedJointMath.JointName(index)) : null;
            return jd != null && jd.sign < 0 ? -1 : 1;
        }
    }
}
