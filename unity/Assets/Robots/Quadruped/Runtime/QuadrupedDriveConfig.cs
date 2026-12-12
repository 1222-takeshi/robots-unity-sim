// 関節ごとのドライブ設定（ScriptableObject）。Assets/Robots/Quadruped/Config/QuadrupedDriveConfig.asset に置く想定。
// 値の出典は profiles/quadruped/default.yaml の drive 節（型式既定）。
// stiffness・damping は SO-101 型式既定の名目値を出発点とする仮値、forceLimit は URDF の effort（0.18 N·m）。
// 同定・調整は後続で行う（プロファイル側のコメントと同じ前提）。
using System;
using UnityEngine;

namespace Robots.Quadruped
{
    [Serializable]
    public class QuadrupedJointDrive
    {
        [Tooltip("URDF の関節名")] public string jointName;
        [Tooltip("URDF の子リンク名（GameObject 名で ArticulationBody を探す）")] public string childLink;
        [Tooltip("ArticulationDrive.stiffness")] public float stiffness = 10000f;
        [Tooltip("ArticulationDrive.damping")] public float damping = 100f;
        [Tooltip("ArticulationDrive.forceLimit [N·m]")] public float forceLimit = 0.18f;
        [Tooltip("ArticulationBody.jointFriction")] public float jointFriction = 0.05f;
        [Tooltip("ArticulationBody.angularDamping")] public float angularDamping = 0.05f;
        [Tooltip("URDF の正の回転と Unity のドライブの正の向きが同じなら +1、逆なら -1（駆動確認で実測して決める）")] public int sign = 1;
    }

    [CreateAssetMenu(menuName = "Robots/Quadruped/Drive Config", fileName = "QuadrupedDriveConfig")]
    public class QuadrupedDriveConfig : ScriptableObject
    {
        [Tooltip("true なら Start でドライブの値を ArticulationBody に書き込む")] public bool applyOnStart = true;
        [Tooltip("ドライブの種類。Unity 6 の既定は Force")] public ArticulationDriveType driveType = ArticulationDriveType.Force;
        [Tooltip("ArticulationBody.solverIterations（0 なら変えない）")] public int solverIterations = 0;
        [Tooltip("ArticulationBody.solverVelocityIterations（0 なら変えない）")] public int solverVelocityIterations = 0;
        public QuadrupedJointDrive[] joints = CreateDefaultJoints();

        public static QuadrupedJointDrive[] CreateDefaultJoints()
        {
            var n = QuadrupedJointMath.JointCount;
            var list = new QuadrupedJointDrive[n];
            for (int i = 0; i < n; i++)
            {
                list[i] = new QuadrupedJointDrive
                {
                    jointName = QuadrupedJointMath.JointName(i),
                    childLink = QuadrupedJointMath.ChildLinks[i],
                };
            }
            return list;
        }

        public QuadrupedJointDrive Find(string jointName)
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
