// 関節ごとのドライブ設定（ScriptableObject）。Assets/Robots/SO101/Config/SO101DriveConfig.asset に置く想定。
// stiffness・damping は URDF に値がないので、ここで決める（初期値は仮。ステップ応答の評価で調整する）。
// forceLimit の初期値は URDF の effort（10 N·m）。
using System;
using UnityEngine;

namespace Robots.SO101
{
    [Serializable]
    public class SO101JointDrive
    {
        [Tooltip("URDF の関節名")] public string jointName;
        [Tooltip("URDF の子リンク名（UrdfJoint が見つからないときに GameObject 名で探す）")] public string childLink;
        [Tooltip("ArticulationDrive.stiffness（Unity の公式資料では Nm/rad。実際の効き方は Play で確かめて決める）")] public float stiffness = 10000f;
        [Tooltip("ArticulationDrive.damping（stiffness と同じ基準。Play で確かめて決める）")] public float damping = 100f;
        [Tooltip("ArticulationDrive.forceLimit [N·m]")] public float forceLimit = 10f;
        [Tooltip("ArticulationBody.jointFriction")] public float jointFriction = 0.05f;
        [Tooltip("ArticulationBody.angularDamping")] public float angularDamping = 0.05f;
        [Tooltip("URDF の正の回転と Unity のドライブの正の向きが同じなら +1、逆なら -1（関節ごとに Play で確かめて決める）")] public int sign = 1;
    }

    [CreateAssetMenu(menuName = "Robots/SO101/Drive Config", fileName = "SO101DriveConfig")]
    public class SO101DriveConfig : ScriptableObject
    {
        [Tooltip("true なら Start でドライブの値を ArticulationBody に書き込む")] public bool applyOnStart = true;
        [Tooltip("ドライブの種類。Unity 6 の既定は Force")] public ArticulationDriveType driveType = ArticulationDriveType.Force;
        [Tooltip("ArticulationBody.solverIterations（0 なら変えない）")] public int solverIterations = 0;
        [Tooltip("ArticulationBody.solverVelocityIterations（0 なら変えない）")] public int solverVelocityIterations = 0;
        public SO101JointDrive[] joints = CreateDefaultJoints();

        public static SO101JointDrive[] CreateDefaultJoints()
        {
            var n = SO101JointMath.JointCount;
            var list = new SO101JointDrive[n];
            for (int i = 0; i < n; i++)
            {
                var drive = new SO101JointDrive { jointName = SO101JointMath.JointName(i), childLink = SO101JointMath.ChildLinks[i] };
                // damping の既定はアセット（Config/SO101DriveConfig.asset、現在の正）と揃える。
                // shoulder_pan / shoulder_lift は、ステップ応答で damping 100 では
                // 17〜38 % overshoot したため 400 に上げた値（2026-11-01 の調整）。
                // クラス既定（SO101JointDrive.damping = 100）は関節によらない単一値なので、
                // 関節ごとの既定はここで持つ。他関節は 100 のまま。
                if (drive.jointName == "shoulder_pan" || drive.jointName == "shoulder_lift")
                    drive.damping = 400f;
                // stiffness もアセットと揃える。shoulder_lift は 40000
                // （2026-12-07 に型式既定へ採用。クラス既定の
                // 10000 は他関節のまま）。
                if (drive.jointName == "shoulder_lift")
                    drive.stiffness = 40000f;
                list[i] = drive;
            }
            return list;
        }

        public SO101JointDrive Find(string jointName)
        {
            if (joints == null) return null;
            foreach (var j in joints) if (j != null && j.jointName == jointName) return j;
            return null;
        }

        void OnValidate()
        {
            if (joints == null) return;
            foreach (var j in joints)
            {
                if (j == null) continue;
                if (j.sign != 1 && j.sign != -1) j.sign = 1;
                j.stiffness = Mathf.Max(0f, j.stiffness);
                j.damping = Mathf.Max(0f, j.damping);
                j.forceLimit = Mathf.Max(0f, j.forceLimit);
            }
        }
    }
}
