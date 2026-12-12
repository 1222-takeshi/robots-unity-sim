// 仮想 Pico と Unity 車体のあいだの受け渡し口。
// コアは通信とファームウェアの振る舞いだけを持ち、車体の動かし方はここを通じて車体側に任せる。
namespace Robots.DiffDrive
{
    /// <summary>仮想 Pico からの指令を受ける車体側の口。Unity のメインスレッドから呼ばれる。</summary>
    public interface IVirtualPicoVehicle
    {
        /// <summary>
        /// 左右の指令を渡す。target は VEL 値（-255〜255）、omega はファームウェアモデルが
        /// いま出そうとしている車輪の角速度 [rad/s]（符号つき）。
        /// </summary>
        void SetWheelCommand(int targetLeft, int targetRight, double omegaLeftRadPerSec, double omegaRightRadPerSec);

        /// <summary>サーバ停止・コンポーネント無効化のとき。車輪を即座に止めること。</summary>
        void StopWheels();
    }

    /// <summary>
    /// 車体側の実測値を返す口（任意）。Unity のメインスレッドから呼ばれる。
    /// encRpm はファームウェア単位の rpm（符号の扱いは車体側の換算に合わせる）、
    /// imuYawDeg は度、gyroZDegPerSec は度/秒。
    /// </summary>
    public interface IVirtualPicoVehicleFeedback
    {
        bool TryGetMeasured(out double encRpmLeft, out double encRpmRight,
            out double imuYawDeg, out double gyroZDegPerSec);
    }

    /// <summary>
    /// 実測値の最新スナップショット。メインスレッドが書き、サーバスレッドが
    /// VirtualPicoCore.FeedbackProvider として読む。
    /// </summary>
    public sealed class VirtualPicoFeedbackSnapshot
    {
        readonly object gate = new object();
        double encRpmLeft;
        double encRpmRight;
        double imuYawDeg;
        double gyroZDegPerSec;
        bool hasValue;

        public void Update(double encRpmLeftValue, double encRpmRightValue,
            double imuYawDegValue, double gyroZDegPerSecValue)
        {
            lock (gate)
            {
                encRpmLeft = encRpmLeftValue;
                encRpmRight = encRpmRightValue;
                imuYawDeg = imuYawDegValue;
                gyroZDegPerSec = gyroZDegPerSecValue;
                hasValue = true;
            }
        }

        public void Clear()
        {
            lock (gate) hasValue = false;
        }

        /// <summary>VirtualPicoFeedbackProvider としてそのまま渡せる形。</summary>
        public bool TryRead(out double encRpmLeftValue, out double encRpmRightValue,
            out double imuYawDegValue, out double gyroZDegPerSecValue)
        {
            lock (gate)
            {
                encRpmLeftValue = encRpmLeft;
                encRpmRightValue = encRpmRight;
                imuYawDegValue = imuYawDeg;
                gyroZDegPerSecValue = gyroZDegPerSec;
                return hasValue;
            }
        }
    }
}
