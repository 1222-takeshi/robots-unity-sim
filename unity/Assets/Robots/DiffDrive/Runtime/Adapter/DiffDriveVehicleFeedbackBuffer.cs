// 実測フィードバックの最新サンプルと鮮度管理（UnityEngine に依存しない）。
// 車体側が物理ステップのたびに Update し、仮想 Pico 側が TryRead する。
// サンプルから maxAge 秒を超えたら古い値として捨て、false を返す。
// 仮想 Pico の制御周期は 0.1 s なので、上限の想定は 3 周期ぶんの 0.3 s。
// 取得に失敗した側は Clear して、古い値を出し続けないようにする。
namespace Robots.DiffDrive
{
    public sealed class DiffDriveVehicleFeedbackBuffer
    {
        double encRpmLeft;
        double encRpmRight;
        double imuYawDeg;
        double gyroZDegPerSec;
        double sampleTime;
        bool hasValue;

        public bool HasValue => hasValue;
        public double SampleTime => sampleTime;

        public void Update(double encRpmLeftValue, double encRpmRightValue,
            double imuYawDegValue, double gyroZDegPerSecValue, double now)
        {
            encRpmLeft = encRpmLeftValue;
            encRpmRight = encRpmRightValue;
            imuYawDeg = imuYawDegValue;
            gyroZDegPerSec = gyroZDegPerSecValue;
            sampleTime = now;
            hasValue = true;
        }

        public void Clear()
        {
            hasValue = false;
        }

        /// <summary>新鮮なサンプルがあれば true。maxAge 秒を超えた古いサンプルは false。
        /// 時刻がわずかに戻った場合（age が負）は新しいものとして扱う。</summary>
        public bool TryRead(double now, double maxAge,
            out double encRpmLeftValue, out double encRpmRightValue,
            out double imuYawDegValue, out double gyroZDegPerSecValue)
        {
            encRpmLeftValue = encRpmLeft;
            encRpmRightValue = encRpmRight;
            imuYawDegValue = imuYawDeg;
            gyroZDegPerSecValue = gyroZDegPerSec;
            if (!hasValue) return false;
            return now - sampleTime <= maxAge;
        }
    }
}
