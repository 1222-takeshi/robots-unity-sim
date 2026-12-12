// SO-101 のルート（URDF Importer が作った Prefab のルート）に付ける。
// 関節の対応表を作り、ドライブ設定を書き込み、リンク同士の衝突を無効にする。
// 指令の受信（SO101JointCommandSubscriber）と状態の送信（SO101JointStatePublisher）はこの対応表を使う。
using UnityEngine;

namespace Robots.SO101
{
    [DisallowMultipleComponent]
    [DefaultExecutionOrder(-50)]
    public class SO101Arm : MonoBehaviour
    {
        public const float ExpectedFixedDeltaTime = 0.005f;

        [Tooltip("関節ごとのドライブ設定")] public SO101DriveConfig driveConfig;
        [Tooltip("アームのリンク同士の衝突を無効にする（床・環境との衝突は残す）")] public bool ignoreSelfCollision = true;
        [Tooltip("Time.fixedDeltaTime が 0.005 s でなければ警告する（値は変えない。Project Settings > Time で設定する）")] public bool warnIfFixedDeltaTimeDiffers = true;

        public SO101JointMap Map { get; private set; }
        public bool Ready => Map != null && Map.Complete;

        void Awake()
        {
            if (driveConfig == null)
            {
                Debug.LogWarning("[SO101] driveConfig が未設定です。既定値で動かします（Robots/SO101/3. Add runtime components で設定できます）");
                driveConfig = ScriptableObject.CreateInstance<SO101DriveConfig>();
            }
            Map = SO101JointMap.Build(transform, driveConfig);
            if (!Map.Complete)
                Debug.LogError("[SO101] 見つからない関節: " + string.Join(", ", Map.missing) + "（URDF Importer で取り込んだ Prefab か確認）");
            if (ignoreSelfCollision) SO101SelfCollision.IgnoreAll(transform);
        }

        void Start()
        {
            WarnAboutImporterController();
            if (warnIfFixedDeltaTimeDiffers && Mathf.Abs(Time.fixedDeltaTime - ExpectedFixedDeltaTime) > 1e-6f)
                Debug.LogWarning($"[SO101] Time.fixedDeltaTime = {Time.fixedDeltaTime} s（前提は {ExpectedFixedDeltaTime} s）");
            if (driveConfig.applyOnStart && Map != null) Map.ApplyDrives(driveConfig);
            if (Map != null)
            {
                // 目標を今の位置に合わせる（Play 直後に 0 へ跳ばないように）
                for (int i = 0; i < Map.bodies.Length; i++)
                {
                    var ab = Map.bodies[i];
                    if (ab == null || ab.jointPosition.dofCount < 1) continue;
                    var d = ab.xDrive;
                    d.target = SO101JointMath.RadToDeg(ab.jointPosition[0]);
                    ab.xDrive = d;
                }
            }
        }

        // URDF Importer の Controller は Start で forceLimit・jointFriction・angularDamping を上書きし、
        // 各関節に JointControl（キーボード操作）を付ける。指令と競合するので、Prefab からは外しておく。
        void WarnAboutImporterController()
        {
#if SO101_URDF_IMPORTER
            var c = GetComponent<Unity.Robotics.UrdfImporter.Control.Controller>();
            if (c != null && c.enabled)
                Debug.LogWarning("[SO101] URDF Importer の Controller が有効です。ドライブ設定が上書きされます（Robots/SO101/3. Add runtime components で外せます）");
#endif
        }

        /// <summary>関節 index の今の位置 [rad]（ROS の向き）。</summary>
        public double PositionRad(int index)
        {
            var ab = Map?.bodies[index];
            if (ab == null || ab.jointPosition.dofCount < 1) return double.NaN;
            return SO101JointMath.FromDriveRad(ab.jointPosition[0], Map.Sign(index, driveConfig));
        }

        /// <summary>関節 index の今の速度 [rad/s]（ROS の向き）。</summary>
        public double VelocityRad(int index)
        {
            var ab = Map?.bodies[index];
            if (ab == null || ab.jointVelocity.dofCount < 1) return double.NaN;
            return SO101JointMath.FromDriveRad(ab.jointVelocity[0], Map.Sign(index, driveConfig));
        }

        /// <summary>関節 index のドライブが出している力 [N·m]（ROS の向き）。取れなければ NaN。</summary>
        public double EffortNm(int index)
        {
            var ab = Map?.bodies[index];
            if (ab == null || ab.driveForce.dofCount < 1) return double.NaN;
            return SO101JointMath.FromDriveRad(ab.driveForce[0], Map.Sign(index, driveConfig));
        }
    }
}
