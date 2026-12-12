// DiffDrive 用の真値パブリッシャ（geometry_msgs/PoseStamped）。
// 車体ルートの Unity ワールド姿勢（実際の姿勢）を map フレームの姿勢として
// /sim/truth に出す。評価専用のチャネルで、ロボット側の推定（/odom・/tf・
// /imu）には一切使わない。公開契約どおり /odom・/tf・/imu は Unity から
// 直接出さない、という約束は変えない（これは推定の入力ではなく、
// 推定結果と突き合わせるための物差しである）。
// stamp は /clock と同じ物理時刻（Time.fixedTimeAsDouble）を使うので、
// /odom の stamp と同じ軸で並べられる。/sim/reset では時刻を巻き戻さず、
// 姿勢はリセット後の実際の姿勢（開始姿勢）をそのまま反映する。
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive
{
    public class DiffDriveTruthPublisher : MonoBehaviour
    {
        [Tooltip("真値を出すトピック（geometry_msgs/PoseStamped）。評価専用")]
        public string topic = DiffDriveTruthMath.DefaultTopic;

        [Tooltip("header.frame_id。真値は map フレーム（部屋中心＝開始姿勢）で表す")]
        public string frameId = DiffDriveTruthMath.DefaultFrameId;

        [Tooltip("publish 周期 [Hz]")]
        [Min(0.01f)]
        public float publishRateHz = DiffDriveTruthMath.DefaultPublishRateHz;

        [Tooltip("ROS-TCP-Connector の publisher queue size")]
        [Min(1)]
        public int publisherQueueSize = 10;

        [Tooltip("真値として読む対象。未設定なら自分の Transform を使う")]
        public Transform target;

        ROSConnection m_Ros;
        bool m_Started;
        int m_Step;
        int m_StepsPerPublish = 1;

        public long PublishedCount { get; private set; }

        public Transform Target => target != null ? target : transform;

        void Start()
        {
            if (!DiffDriveTruthMath.IsValidConfiguration(topic, frameId, publishRateHz))
            {
                Debug.LogError($"[DiffDrive] invalid truth configuration topic={topic} frameId={frameId} rate={publishRateHz}");
                return;
            }

            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<PoseStampedMsg>(topic, Mathf.Max(1, publisherQueueSize), false);
            m_StepsPerPublish = DiffDriveTimeMath.StepsPerPublish(publishRateHz, Time.fixedDeltaTime);
            m_Started = true;
            Debug.Log($"[DiffDrive] publish {topic} (frame {frameId}) every {m_StepsPerPublish} physics steps ({publishRateHz:F1} Hz requested)");
        }

        void FixedUpdate()
        {
            if (!m_Started)
                return;
            if (m_Step++ % m_StepsPerPublish != 0)
                return;

            PublishTruth();
        }

        void PublishTruth()
        {
            Transform t = Target;
            Vector3 position = t.position;
            Vector3 forward = t.forward;

            DiffDriveTruthMath.RosPosition(position.x, position.z, out double x, out double y);
            double yaw = DiffDriveTruthMath.RosYaw(forward.x, forward.z);
            DiffDriveTruthMath.RosQuaternion(yaw, out double qx, out double qy, out double qz, out double qw);

            var header = new HeaderMsg
            {
                stamp = DiffDriveTimeMath.CreateTimeMsg(Time.fixedTimeAsDouble),
                frame_id = frameId,
            };
            var message = new PoseStampedMsg(
                header,
                new PoseMsg(
                    new PointMsg(x, y, 0.0),
                    new QuaternionMsg(qx, qy, qz, qw)));
            m_Ros.Publish(topic, message);
            PublishedCount++;
        }
    }
}
