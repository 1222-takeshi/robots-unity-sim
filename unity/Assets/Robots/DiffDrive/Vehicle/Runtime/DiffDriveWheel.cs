// 1つの駆動輪。車体の移動は扱わず、この車輪の回転だけを進める。
// 仮想Pico側は DiffDriveVehicle 経由で左右速度を与え、車輪の見た目と
// エンコーダ相当の累積角はこのコンポーネントが保持する。
// 指令角速度は DiffDriveMotorModel（ゲイン・デッドバンド・一次遅れ）を通して
// 実際の角速度になり、回転と接地点速度は実際の角速度で進む。モーターモデルの
// 既定値は理想（ゲイン 1、デッドバンド 0、時定数 0）で、その場合は従来どおり
// 指令がそのまま実際の角速度になる。
using System;
using UnityEngine;

namespace Robots.DiffDrive.Vehicle
{
    public sealed class DiffDriveWheel : MonoBehaviour
    {
        [Tooltip("回転させる Transform。未設定ならこの GameObject")]
        public Transform rotatingPart;
        [Tooltip("車輪半径 [m]")]
        public float wheelRadius = DiffDriveVehicleDimensions.UrdfDefaults.WheelRadius;

        [Header("モーターモデル（実車の個体差の近似）")]
        [Tooltip("指令角速度への倍率。実車のトリム（PWM_TRIM）に対応。既定 1 = 理想")]
        public float motorGain = 1f;
        [Tooltip("この角速度 [rad/s] 以下の指令では動かない。実車のデッドバンド（回り始める目標速度）に対応。既定 0")]
        public float motorDeadbandRadPerSec = 0f;
        [Tooltip("一次遅れの時定数 [s]。実車の PID + エンコーダで達成される速度応答の立ち上がりに対応。既定 0 = 遅れなし")]
        public float motorTimeConstantSec = 0f;

        readonly DiffDriveMotorModel m_MotorModel = new DiffDriveMotorModel();
        float m_SyncedGain = float.NaN;
        float m_SyncedDeadbandRadPerSec = float.NaN;
        float m_SyncedTimeConstantSec = float.NaN;

        Quaternion m_InitialLocalRotation;
        bool m_HasInitialLocalRotation;

        /// <summary>この車輪のモーターモデル。Inspector の motor* 項目が反映される。</summary>
        public DiffDriveMotorModel MotorModel
        {
            get
            {
                SyncMotorModel();
                return m_MotorModel;
            }
        }

        /// <summary>モーターモデルを通した実際の角速度 [rad/s]。回転・接地点速度・エンコーダ相当の実測はこちら。</summary>
        public float AngularVelocityRadPerSec => MotorModel.ActualRadPerSec;
        /// <summary>最後に受けた指令角速度 [rad/s]（モーターモデル適用前）。</summary>
        public float CommandedAngularVelocityRadPerSec => MotorModel.CommandedRadPerSec;
        /// <summary>ゲイン・デッドバンド適用後の目標角速度 [rad/s]（一次遅れの追従先）。</summary>
        public float TargetAngularVelocityRadPerSec => MotorModel.TargetRadPerSec;
        public float AngleRad { get; private set; }
        public float SurfaceSpeed => DiffDriveKinematics.SurfaceSpeed(AngularVelocityRadPerSec, wheelRadius);

        void Awake()
        {
            CaptureInitialRotation();
            SyncMotorModel();
        }

        public void Configure(Transform part, float radius)
        {
            DiffDriveKinematics.RequirePositiveFinite(radius, nameof(radius));
            rotatingPart = part != null ? part : transform;
            wheelRadius = radius;
            CaptureInitialRotation(true);
            SyncMotorModel();
        }

        public void SetAngularVelocity(float angularVelocityRadPerSec)
        {
            MotorModel.SetCommand(angularVelocityRadPerSec);
        }

        public void SetSurfaceSpeed(float surfaceSpeedMetersPerSec)
        {
            SetAngularVelocity(DiffDriveKinematics.AngularVelocity(surfaceSpeedMetersPerSec, wheelRadius));
        }

        public void Advance(float deltaTime)
        {
            DiffDriveKinematics.RequireFinite(deltaTime, nameof(deltaTime));
            if (deltaTime < 0f) throw new ArgumentOutOfRangeException(nameof(deltaTime), "deltaTime は 0 以上が必要です");
            if (deltaTime == 0f) return;

            float actualRadPerSec = MotorModel.Advance(deltaTime);
            if (actualRadPerSec == 0f) return;

            CaptureInitialRotation();
            float deltaRad = actualRadPerSec * deltaTime;
            AngleRad += deltaRad;
            Transform part = rotatingPart != null ? rotatingPart : transform;
            part.Rotate(Vector3.right, deltaRad * Mathf.Rad2Deg, Space.Self);
        }

        public void ResetRotation()
        {
            MotorModel.Reset();
            AngleRad = 0f;
            CaptureInitialRotation();
            Transform part = rotatingPart != null ? rotatingPart : transform;
            if (m_HasInitialLocalRotation) part.localRotation = m_InitialLocalRotation;
        }

        void SyncMotorModel()
        {
            if (m_SyncedGain == motorGain &&
                m_SyncedDeadbandRadPerSec == motorDeadbandRadPerSec &&
                m_SyncedTimeConstantSec == motorTimeConstantSec) return;
            m_MotorModel.Configure(motorGain, motorDeadbandRadPerSec, motorTimeConstantSec);
            m_SyncedGain = motorGain;
            m_SyncedDeadbandRadPerSec = motorDeadbandRadPerSec;
            m_SyncedTimeConstantSec = motorTimeConstantSec;
        }

        void CaptureInitialRotation(bool force = false)
        {
            if (m_HasInitialLocalRotation && !force) return;
            Transform part = rotatingPart != null ? rotatingPart : transform;
            m_InitialLocalRotation = part.localRotation;
            m_HasInitialLocalRotation = true;
        }
    }
}
