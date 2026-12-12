// Quadruped の Unity 側の根元コンポーネント。プレハブ（Editor/QuadrupedModelBuilder が生成）の根元に付く。
// 役目: ①関節名 ↔ ArticulationBody の対応を作る ②Start でドライブの値を入れる
// （何もしないと Play 開始時に target 0 へ寄るので、開始時に今の関節位置を target に入れる）
// ③ROS 側へ関節の位置・速度・力を返すための読み口を提供する。
// ルートの ArticulationBody は可動（immovable = false）で、機体は物理で立つ。
using UnityEngine;

namespace Robots.Quadruped
{
    public class QuadrupedRobot : MonoBehaviour
    {
        [Tooltip("ドライブ設定（Assets/Robots/Quadruped/Config/QuadrupedDriveConfig.asset）")]
        public QuadrupedDriveConfig driveConfig;

        [Tooltip("自分のリンク同士の衝突を無効にする")] public bool ignoreSelfCollision = true;

        [Tooltip("Time.fixedDeltaTime が想定と違ったら警告する")] public bool warnIfFixedDeltaTimeDiffers = true;
        public const float ExpectedFixedDeltaTime = 0.005f;

        public QuadrupedJointMap Map { get; private set; }
        public QuadrupedDriveConfig Config => driveConfig;
        bool initialized;

        void Awake() { Initialize(); }

        /// <summary>対応表の構築と自己衝突の無効化（Awake から呼ぶ。EditMode テスト用に公開し、再入しても安全）。</summary>
        public void Initialize()
        {
            if (initialized) return;
            initialized = true;
            if (driveConfig == null)
            {
                Debug.LogWarning("[Quadruped] driveConfig が未設定です。QuadrupedDriveConfig の既定値で動きます（Inspector で Config のアセットを指してください）");
                driveConfig = ScriptableObject.CreateInstance<QuadrupedDriveConfig>();
                driveConfig.joints = QuadrupedDriveConfig.CreateDefaultJoints();
            }
            Map = QuadrupedJointMap.Build(transform, driveConfig);
            if (!Map.Complete)
                Debug.LogError($"[Quadruped] 見つからない関節があります: {string.Join(", ", Map.missing)}");
            if (ignoreSelfCollision)
                QuadrupedSelfCollision.IgnoreAll(transform);
        }

        void Start()
        {
            if (driveConfig.applyOnStart) Map.ApplyDrives(driveConfig);
            // Play 開始時に target 0 へ飛ばないよう、ドライブの target を今の関節位置に合わせる
            // （jointPosition はドライブ側の rad、xDrive.target は度なので RadToDeg でそろえる）。
            for (int i = 0; i < Map.bodies.Length; i++)
            {
                var ab = Map.bodies[i];
                if (ab == null) continue;
                var d = ab.xDrive;
                d.target = QuadrupedJointMath.RadToDeg(ab.jointPosition.dofCount > 0 ? ab.jointPosition[0] : 0f);
                ab.xDrive = d;
            }
        }

        void OnValidate()
        {
            if (warnIfFixedDeltaTimeDiffers && Mathf.Abs(Time.fixedDeltaTime - ExpectedFixedDeltaTime) > 1e-6f)
                Debug.LogWarning($"[Quadruped] Time.fixedDeltaTime = {Time.fixedDeltaTime} です。想定は {ExpectedFixedDeltaTime}（Project Settings > Time）。");
        }

        public double PositionRad(int index)
        {
            var ab = Map != null ? Map.bodies[index] : null;
            if (ab == null || ab.jointPosition.dofCount == 0) return 0.0;
            return QuadrupedJointMath.FromDriveRad(ab.jointPosition[0], Map.Sign(index, driveConfig));
        }

        public double VelocityRad(int index)
        {
            var ab = Map != null ? Map.bodies[index] : null;
            if (ab == null || ab.jointVelocity.dofCount == 0) return 0.0;
            return QuadrupedJointMath.FromDriveRad(ab.jointVelocity[0], Map.Sign(index, driveConfig));
        }

        public double EffortNm(int index)
        {
            var ab = Map != null ? Map.bodies[index] : null;
            if (ab == null || ab.driveForce.dofCount == 0) return 0.0;
            return QuadrupedJointMath.FromDriveRad(ab.driveForce[0], Map.Sign(index, driveConfig));
        }
    }
}
