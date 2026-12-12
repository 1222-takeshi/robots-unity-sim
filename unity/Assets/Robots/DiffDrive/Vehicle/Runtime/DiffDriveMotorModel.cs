// 1車輪ぶんのモーターモデル。指令角速度がそのまま車輪の回転になる理想モデルに、
// 実車の個体差を近似する3要素（ゲイン・デッドバンド・一次遅れ）を挟む。
// モデル化の対象は、実車 Pico の PID + エンコーダで達成される車輪速度の応答であり、
// ファームウェア側のランプ等（VirtualPicoWheelModel）はここでは扱わない。
// 既定値（ゲイン 1、デッドバンド 0、時定数 0）では指令がそのまま実際の角速度になり、
// 従来の理想モデルと完全に同じ動作になる。
using System;

namespace Robots.DiffDrive.Vehicle
{
    public sealed class DiffDriveMotorModel
    {
        /// <summary>指令角速度への倍率（トリム）。実車の PWM_TRIM に対応する。</summary>
        public float Gain { get; private set; } = 1f;
        /// <summary>この角速度 [rad/s] 以下の指令では動かない。実車のデッドバンドに対応する。</summary>
        public float DeadbandRadPerSec { get; private set; }
        /// <summary>一次遅れの時定数 [s]。0 なら遅れなし。実車の PID 後の応答の立ち上がりに対応する。</summary>
        public float TimeConstantSec { get; private set; }

        /// <summary>最後に受けた指令角速度 [rad/s]（モデル適用前）。</summary>
        public float CommandedRadPerSec { get; private set; }
        /// <summary>ゲイン・デッドバンド適用後の目標角速度 [rad/s]（一次遅れの追従先）。</summary>
        public float TargetRadPerSec { get; private set; }
        /// <summary>実際の角速度 [rad/s]。車輪の回転とエンコーダ相当の実測はこちらで進む。</summary>
        public float ActualRadPerSec { get; private set; }

        /// <summary>既定値のまま（指令 = 実際の角速度）かどうか。</summary>
        public bool IsIdeal => Gain == 1f && DeadbandRadPerSec == 0f && TimeConstantSec == 0f;

        public void Configure(float gain, float deadbandRadPerSec, float timeConstantSec)
        {
            DiffDriveKinematics.RequirePositiveFinite(gain, nameof(gain));
            DiffDriveKinematics.RequireFinite(deadbandRadPerSec, nameof(deadbandRadPerSec));
            if (deadbandRadPerSec < 0f)
                throw new ArgumentOutOfRangeException(nameof(deadbandRadPerSec), "デッドバンドは 0 以上が必要です");
            DiffDriveKinematics.RequireFinite(timeConstantSec, nameof(timeConstantSec));
            if (timeConstantSec < 0f)
                throw new ArgumentOutOfRangeException(nameof(timeConstantSec), "時定数は 0 以上が必要です");

            Gain = gain;
            DeadbandRadPerSec = deadbandRadPerSec;
            TimeConstantSec = timeConstantSec;
            TargetRadPerSec = ComputeTarget(CommandedRadPerSec);
            if (TimeConstantSec == 0f) ActualRadPerSec = TargetRadPerSec;
        }

        public void SetCommand(float commandedRadPerSec)
        {
            DiffDriveKinematics.RequireFinite(commandedRadPerSec, nameof(commandedRadPerSec));
            CommandedRadPerSec = commandedRadPerSec;
            TargetRadPerSec = ComputeTarget(commandedRadPerSec);
            if (TimeConstantSec == 0f) ActualRadPerSec = TargetRadPerSec;
        }

        /// <summary>一次遅れを dt 秒ぶん進め、実際の角速度 [rad/s] を返す。</summary>
        public float Advance(float deltaTime)
        {
            DiffDriveKinematics.RequireFinite(deltaTime, nameof(deltaTime));
            if (deltaTime < 0f) throw new ArgumentOutOfRangeException(nameof(deltaTime), "deltaTime は 0 以上が必要です");
            if (deltaTime == 0f) return ActualRadPerSec;
            if (TimeConstantSec == 0f)
            {
                ActualRadPerSec = TargetRadPerSec;
                return ActualRadPerSec;
            }

            float alpha = 1f - (float)Math.Exp(-(double)deltaTime / TimeConstantSec);
            ActualRadPerSec += (TargetRadPerSec - ActualRadPerSec) * alpha;
            return ActualRadPerSec;
        }

        public void Reset()
        {
            CommandedRadPerSec = 0f;
            TargetRadPerSec = 0f;
            ActualRadPerSec = 0f;
        }

        float ComputeTarget(float commandedRadPerSec)
        {
            if (Math.Abs(commandedRadPerSec) <= DeadbandRadPerSec) return 0f;
            return commandedRadPerSec * Gain;
        }
    }
}
