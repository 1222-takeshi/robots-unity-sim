// 仮想 Pico を Unity シーンに置くためのコンポーネント。
// TCP サーバ（VirtualPicoServer）とファームウェアモデル（VirtualPicoCore）を起動し、
// 指令を IVirtualPicoVehicle を実装した車体コンポーネントへ渡す。
// 車体が IVirtualPicoVehicleFeedback も実装し、useVehicleFeedback が有効なら、
// ENC / IMU 行は内部モデルではなく車体の実測値で作る。
using System.Collections.Concurrent;
using UnityEngine;

namespace Robots.DiffDrive
{
    public sealed class VirtualPicoBehaviour : MonoBehaviour
    {
        [Header("接続")]
        [SerializeField] string host = "0.0.0.0";
        [SerializeField] int port = 9000;

        [Header("車体（真値）")]
        [SerializeField] double wheelRadius = 0.0335915;
        [SerializeField] double wheelSeparation = 0.12873;
        [SerializeField] double imuYawOffsetDeg = 0.0;

        [Header("ファームウェアモデル")]
        [SerializeField] double targetRpmMaxFw = 50.0;
        [SerializeField] double rampRpmPerStep = 5.0;
        [SerializeField] double ctrlPeriod = 0.1;
        [SerializeField] double watchdogSec = 0.3;
        [SerializeField] double trueEncoderSlits = 20.0;
        [SerializeField] double trueEncoderGearRatio = 1.0;
        [SerializeField] double encoderEdgesPerSlit = 1.0;
        [SerializeField] double firmwareEncoderSlits = 24.0;
        [SerializeField] bool quantize = false;
        [SerializeField] bool signedEnc = false;
        [SerializeField] bool fwStopDir = false;

        [Header("車体との受け渡し")]
        [Tooltip("IVirtualPicoVehicle を実装したコンポーネント。空なら同じ GameObject から探す")]
        [SerializeField] MonoBehaviour vehicleComponent;
        [Tooltip("有効なら ENC / IMU 行を車体の実測値（IVirtualPicoVehicleFeedback）で作る")]
        [SerializeField] bool useVehicleFeedback = false;
        [SerializeField] bool logEvents = true;

        readonly ConcurrentQueue<string> logQueue = new ConcurrentQueue<string>();
        VirtualPicoCore core;
        VirtualPicoServer server;
        VirtualPicoFeedbackSnapshot feedbackSnapshot;
        IVirtualPicoVehicle vehicle;
        IVirtualPicoVehicleFeedback vehicleFeedback;
        bool started;

        public VirtualPicoCore Core => core;
        public bool IsRunning => server != null && server.IsRunning;
        /// <summary>実際に待ち受けているポート（port に 0 を入れた場合は OS が選んだ値）。</summary>
        public int BoundPort => server != null ? server.Port : 0;

        /// <summary>ROS 側（base_driver）が接続しているか。</summary>
        public bool ClientConnected => server != null && server.ClientConnected;

        /// <summary>待ち受けポートを変える。サーバを作る前（Awake より前）に呼ぶこと。
        /// プレーヤーの引数 -picoPort を反映するために使う。生成後は false を返す。</summary>
        public bool ConfigurePort(int portValue)
        {
            if (core != null)
            {
                Debug.LogWarning("VirtualPicoBehaviour: ConfigurePort は Awake の前に呼んでください", this);
                return false;
            }
            port = portValue;
            return true;
        }

        /// <summary>個体プロファイルの解決値を反映する（車体の真値幾何とファームウェア量）。
        /// コアを作る前（Awake より前）に呼ぶこと。生成後は false を返す。
        /// DiffDriveProfileLoader が解決済みプロファイルを適用するために使う。</summary>
        public bool ConfigureProfile(double wheelRadiusValue, double wheelSeparationValue,
            DiffDriveFirmwareParameters firmware)
        {
            if (core != null)
            {
                Debug.LogWarning("VirtualPicoBehaviour: ConfigureProfile は Awake の前に呼んでください", this);
                return false;
            }
            wheelRadius = wheelRadiusValue;
            wheelSeparation = wheelSeparationValue;
            targetRpmMaxFw = firmware.TargetRpmMax;
            rampRpmPerStep = firmware.RampRpmPerStep;
            ctrlPeriod = firmware.ControlPeriodS;
            watchdogSec = firmware.WatchdogS;
            trueEncoderSlits = firmware.EncoderTrueSlits;
            trueEncoderGearRatio = firmware.EncoderGearRatio;
            encoderEdgesPerSlit = firmware.EncoderEdgesPerSlit;
            firmwareEncoderSlits = firmware.EncoderFirmwareSlits;
            return true;
        }

        // 現在の設定値（プロファイル適用の確認用）。
        public double WheelRadius => wheelRadius;
        public double WheelSeparation => wheelSeparation;
        public double TargetRpmMaxFw => targetRpmMaxFw;
        public double RampRpmPerStep => rampRpmPerStep;
        public double CtrlPeriod => ctrlPeriod;
        public double WatchdogSec => watchdogSec;
        public double TrueEncoderSlits => trueEncoderSlits;
        public double TrueEncoderGearRatio => trueEncoderGearRatio;
        public double EncoderEdgesPerSlit => encoderEdgesPerSlit;
        public double FirmwareEncoderSlits => firmwareEncoderSlits;

        void Awake()
        {
            var wheel = new VirtualPicoWheelModel(
                targetRpmMaxFw, rampRpmPerStep, ctrlPeriod, watchdogSec,
                trueEncoderSlits, trueEncoderGearRatio, encoderEdgesPerSlit, firmwareEncoderSlits,
                quantize, signedEnc, fwStopDir);
            var body = new VirtualPicoBody(wheelRadius, wheelSeparation, imuYawOffsetDeg);
            core = new VirtualPicoCore(wheel, body, 0.0);
            feedbackSnapshot = new VirtualPicoFeedbackSnapshot();
            if (useVehicleFeedback) core.FeedbackProvider = feedbackSnapshot.TryRead;
            server = new VirtualPicoServer(core, host, port,
                logEvents ? (System.Action<string>)(msg => logQueue.Enqueue(msg)) : null);

            MonoBehaviour target = vehicleComponent != null ? vehicleComponent : this;
            vehicle = target as IVirtualPicoVehicle;
            vehicleFeedback = target as IVirtualPicoVehicleFeedback;
            if (vehicle == null && vehicleComponent != null)
                Debug.LogError("VirtualPicoBehaviour: vehicleComponent が IVirtualPicoVehicle を実装していません", this);
            if (useVehicleFeedback && vehicleFeedback == null)
                Debug.LogError("VirtualPicoBehaviour: useVehicleFeedback が有効ですが、車体が IVirtualPicoVehicleFeedback を実装していません", this);
        }

        void OnEnable()
        {
            if (started) return;
            try
            {
                server.Start();
                started = true;
                Debug.Log("VirtualPicoBehaviour: listening on " + host + ":" + server.Port
                    + " (" + core.Wheel.Describe() + ")", this);
            }
            catch (System.Exception e)
            {
                Debug.LogError("VirtualPicoBehaviour: サーバを起動できませんでした: " + e.Message, this);
            }
        }

        void Update()
        {
            while (logQueue.TryDequeue(out string msg))
                Debug.Log("VirtualPico: " + msg, this);
            if (!started || vehicle == null) return;
            core.GetCommandSnapshot(out int targetLeft, out int targetRight,
                out double omegaLeft, out double omegaRight);
            vehicle.SetWheelCommand(targetLeft, targetRight, omegaLeft, omegaRight);
        }

        void FixedUpdate()
        {
            if (!started || !useVehicleFeedback || vehicleFeedback == null) return;
            if (vehicleFeedback.TryGetMeasured(out double encL, out double encR, out double yaw, out double gz))
                feedbackSnapshot.Update(encL, encR, yaw, gz);
            else
                feedbackSnapshot.Clear(); // 実測が取れない・古い間は、前の値を出し続けない
        }

        /// <summary>
        /// 仮想 Pico のコアを初期状態に戻す（/sim/reset の受け手から呼ぶ）。
        /// 周期時計はサーバの時計で合わせ直し、古い実測スナップショットは消す
        /// （リセット前の姿勢の実測を出し続けないため）。
        /// </summary>
        public void ResetCore()
        {
            if (core == null) return;
            if (server != null) server.ResetCore();
            else { lock (core.SyncRoot) core.Reset(0.0); }
            feedbackSnapshot.Clear();
        }

        void OnDisable()
        {
            StopServer();
        }

        void OnDestroy()
        {
            StopServer();
        }

        void StopServer()
        {
            if (!started) return;
            started = false;
            server.Stop();
            feedbackSnapshot.Clear();
            if (vehicle != null) vehicle.StopWheels();
        }
    }
}
