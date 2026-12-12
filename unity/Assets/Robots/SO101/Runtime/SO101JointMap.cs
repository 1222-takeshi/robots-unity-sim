// URDF の関節名 → ArticulationBody の対応表。
// URDF Importer が付ける UrdfJoint.jointName で引き、見つからなければ子リンクの GameObject 名で引く。
using System.Collections.Generic;
using UnityEngine;
#if SO101_URDF_IMPORTER
using Unity.Robotics.UrdfImporter;
#endif

namespace Robots.SO101
{
    public class SO101JointMap
    {
        /// <summary>関節表の並び（SO101JointMath の関節表）。見つからない関節は null。</summary>
        public readonly ArticulationBody[] bodies = new ArticulationBody[SO101JointMath.JointCount];
        public readonly Dictionary<string, ArticulationBody> byName = new Dictionary<string, ArticulationBody>();
        public readonly List<string> missing = new List<string>();

        public bool Complete => missing.Count == 0;

        public static SO101JointMap Build(Transform robotRoot, SO101DriveConfig config)
        {
            var map = new SO101JointMap();
            var fromUrdf = new Dictionary<string, ArticulationBody>();
#if SO101_URDF_IMPORTER
            foreach (var uj in robotRoot.GetComponentsInChildren<UrdfJoint>(true))
            {
                if (string.IsNullOrEmpty(uj.jointName)) continue;
                var ab = uj.GetComponent<ArticulationBody>();
                if (ab != null && !fromUrdf.ContainsKey(uj.jointName)) fromUrdf.Add(uj.jointName, ab);
            }
#endif
            var bodies = robotRoot.GetComponentsInChildren<ArticulationBody>(true);
            for (int i = 0; i < SO101JointMath.JointCount; i++)
            {
                string jn = SO101JointMath.JointName(i);
                ArticulationBody found;
                if (!fromUrdf.TryGetValue(jn, out found))
                {
                    var drive = config != null ? config.Find(jn) : null;
                    string link = drive != null && !string.IsNullOrEmpty(drive.childLink) ? drive.childLink : SO101JointMath.ChildLinks[i];
                    found = null;
                    foreach (var b in bodies) if (b.name == link) { found = b; break; }
                }
                if (found != null && found.jointType != ArticulationJointType.RevoluteJoint)
                {
                    Debug.LogError($"[SO101] {jn} の ArticulationBody が revolute ではありません（{found.jointType}）");
                    found = null;
                }
                map.bodies[i] = found;
                if (found != null) map.byName[jn] = found; else map.missing.Add(jn);
            }
            return map;
        }

        /// <summary>ドライブ設定（stiffness・damping・forceLimit・可動範囲）を ArticulationBody に書き込む。</summary>
        public void ApplyDrives(SO101DriveConfig config)
        {
            if (config == null) return;
            for (int i = 0; i < bodies.Length; i++)
            {
                var ab = bodies[i];
                var jd = config.Find(SO101JointMath.JointName(i));
                if (ab == null || jd == null) continue;
                var d = ab.xDrive;
                d.driveType = config.driveType;
                d.stiffness = jd.stiffness;
                d.damping = jd.damping;
                d.forceLimit = jd.forceLimit;
                // 可動範囲は ROS 側の向きの URDF の値から、sign を反映して入れる（sign = -1 なら上下が入れ替わる）。
                // URDF Importer が入れた可動範囲は、ここで意図して上書きする（SO101JointMath の表 LowerRad/UpperRad が基準）。
                // URDF の limit を変えたときは、表（と ROS 側 so101_joint_commander の joints.py の表）も合わせて変える。
                SO101JointMath.DriveLimitsDeg(i, Sign(i, config), out d.lowerLimit, out d.upperLimit);
                ab.xDrive = d;
                ab.jointFriction = jd.jointFriction;
                ab.angularDamping = jd.angularDamping;
                if (config.solverIterations > 0) ab.solverIterations = config.solverIterations;
                if (config.solverVelocityIterations > 0) ab.solverVelocityIterations = config.solverVelocityIterations;
            }
        }

        public int Sign(int index, SO101DriveConfig config)
        {
            var jd = config != null ? config.Find(SO101JointMath.JointName(index)) : null;
            return jd != null && jd.sign < 0 ? -1 : 1;
        }
    }
}
