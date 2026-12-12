// 仮想 Pico（VirtualPicoBehaviour）と車体（DiffDriveVehicle）のあいだのアダプタ。
// 指令は、仮想 Pico のコアが出す車輪角速度 [rad/s] をそのまま車体へ渡す。
// 符号の対応は DiffDriveKinematics の約束どおりで、右車輪が速いと車体は左へ曲がり、
// ROS の yaw は増える（アダプタ側で符号を触る必要はない）。
// 実測は車体の実状態から ENC（ファームウェア単位 rpm）と IMU（ROS の yaw / gz）を換算して返す。
// サンプルが古くなった場合（アダプタや車体の更新が止まった場合）は TryGetMeasured が
// false を返し、仮想 Pico 側は古い実測値を使い続けない。
using UnityEngine;
using Robots.DiffDrive.Vehicle;

namespace Robots.DiffDrive
{
    public sealed class DiffDriveVehicleAdapter : MonoBehaviour, IVirtualPicoVehicle, IVirtualPicoVehicleFeedback
    {
        [Header("車体")]
        [Tooltip("駆動する車体。空なら自分・親の順に探す")]
        public DiffDriveVehicle vehicle;

        [Header("エンコーダ換算（params_sim.yaml / mock_pico の既定値）")]
        [Tooltip("実エンコーダのスリット数 [パルス/回転]")]
        public double trueEncoderSlits = 20.0;
        [Tooltip("実エンコーダのギア比")]
        public double trueEncoderGearRatio = 1.0;
        [Tooltip("1 スリットあたりのエッジ数")]
        public double encoderEdgesPerSlit = 1.0;
        [Tooltip("ファームウェアが想定するスリット数")]
        public double firmwareEncoderSlits = 24.0;
        [Tooltip("有効なら ENC に車輪の回転方向の符号を付ける（ファームウェアモデルの signedEnc と同じ扱い）")]
        public bool signedEnc = false;

        [Header("実測の鮮度")]
        [Tooltip("この秒数を超えた古い実測値は返さない。制御周期 0.1 s の 3 周期ぶんが既定")]
        public double maxFeedbackAge = 0.3;

        readonly DiffDriveVehicleFeedbackBuffer feedback = new DiffDriveVehicleFeedbackBuffer();

        /// <summary>最後に受けた VEL 値と車輪角速度（表示・確認用）。</summary>
        public int LastTargetLeft { get; private set; }
        public int LastTargetRight { get; private set; }
        public double LastOmegaLeftRadPerSec { get; private set; }
        public double LastOmegaRightRadPerSec { get; private set; }

        /// <summary>いま返せる新鮮な実測があるか。</summary>
        public bool HasFreshFeedback => TryGetMeasuredAt(Time.fixedTimeAsDouble,
            out _, out _, out _, out _);

        double TruePulsesPerRevolution => trueEncoderSlits * trueEncoderGearRatio * encoderEdgesPerSlit;

        void Awake()
        {
            ResolveVehicle();
            if (vehicle == null)
                Debug.LogError("DiffDriveVehicleAdapter: DiffDriveVehicle が見つかりません", this);
        }

        void ResolveVehicle()
        {
            if (vehicle != null) return;
            vehicle = GetComponent<DiffDriveVehicle>();
            if (vehicle == null) vehicle = GetComponentInParent<DiffDriveVehicle>();
        }

        bool VehicleReady => vehicle != null && vehicle.leftWheel != null && vehicle.rightWheel != null;

        // IVirtualPicoVehicle: 指令は角速度をそのまま車体へ渡す。
        public void SetWheelCommand(int targetLeft, int targetRight,
            double omegaLeftRadPerSec, double omegaRightRadPerSec)
        {
            LastTargetLeft = targetLeft;
            LastTargetRight = targetRight;
            LastOmegaLeftRadPerSec = omegaLeftRadPerSec;
            LastOmegaRightRadPerSec = omegaRightRadPerSec;
            ResolveVehicle();
            if (!VehicleReady) return;
            vehicle.SetWheelAngularVelocity((float)omegaLeftRadPerSec, (float)omegaRightRadPerSec);
        }

        public void StopWheels()
        {
            LastTargetLeft = 0;
            LastTargetRight = 0;
            LastOmegaLeftRadPerSec = 0.0;
            LastOmegaRightRadPerSec = 0.0;
            ResolveVehicle();
            if (vehicle != null) vehicle.Stop();
        }

        void FixedUpdate()
        {
            CaptureFeedback(Time.fixedTimeAsDouble);
        }

        /// <summary>いまの車体状態を実測サンプルとして取り込む。
        /// 車体が無い・値が有限でない場合はサンプルを消し、古い値を残さない。</summary>
        public void CaptureFeedback(double now)
        {
            ResolveVehicle();
            if (!VehicleReady)
            {
                feedback.Clear();
                return;
            }
            double omegaLeft = vehicle.leftWheel.AngularVelocityRadPerSec;
            double omegaRight = vehicle.rightWheel.AngularVelocityRadPerSec;
            double yawDeg = DiffDriveVehicleFeedbackMath.RosYawDeg(vehicle.YawRad);
            double gzDeg = DiffDriveVehicleFeedbackMath.RosGyroZDegPerSec(vehicle.UnityYawRateRadPerSec);
            if (!IsFinite(omegaLeft) || !IsFinite(omegaRight) || !IsFinite(yawDeg) || !IsFinite(gzDeg))
            {
                feedback.Clear();
                return;
            }
            double pTrue = TruePulsesPerRevolution;
            feedback.Update(
                DiffDriveVehicleFeedbackMath.EncoderRpm(omegaLeft, pTrue, firmwareEncoderSlits, signedEnc),
                DiffDriveVehicleFeedbackMath.EncoderRpm(omegaRight, pTrue, firmwareEncoderSlits, signedEnc),
                yawDeg, gzDeg, now);
        }

        // IVirtualPicoVehicleFeedback: 新鮮なサンプルのときだけ true。
        public bool TryGetMeasured(out double encRpmLeft, out double encRpmRight,
            out double imuYawDeg, out double gyroZDegPerSec)
        {
            return TryGetMeasuredAt(Time.fixedTimeAsDouble,
                out encRpmLeft, out encRpmRight, out imuYawDeg, out gyroZDegPerSec);
        }

        /// <summary>時刻を指定する形（テスト用）。</summary>
        public bool TryGetMeasuredAt(double now, out double encRpmLeft, out double encRpmRight,
            out double imuYawDeg, out double gyroZDegPerSec)
        {
            return feedback.TryRead(now, maxFeedbackAge,
                out encRpmLeft, out encRpmRight, out imuYawDeg, out gyroZDegPerSec);
        }

        static bool IsFinite(double value)
        {
            return !double.IsNaN(value) && !double.IsInfinity(value);
        }
    }
}
