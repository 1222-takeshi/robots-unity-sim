// DiffDrive 用の /clock（rosgraph_msgs/Clock）。
// 時刻源は Time.fixedTimeAsDouble で、FixedUpdate のたびに出す。
// プロジェクトの Fixed Timestep は 0.005 s なので公称 200 Hz だが、描画フレームに複数の
// 物理ステップがまとまることがあり、ROS 側の到着間隔は一定とは限らない。
// /sim/reset では時刻を巻き戻さない（docs/sim_common/sim_reset.md の時刻の約束に合わせる）。
using RosMessageTypes.Rosgraph;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.DiffDrive
{
    public class DiffDriveClockPublisher : MonoBehaviour
    {
        public const string DefaultTopic = "/clock";

        [Tooltip("出すトピック（rosgraph_msgs/Clock）")]
        public string topic = DefaultTopic;

        [Tooltip("ROS-TCP-Connector の publisher queue size。Endpoint 側で公開 QoS の depth に対応付くかは実接続で確認する")]
        [Min(1)]
        public int publisherQueueSize = 10;

        readonly DiffDriveClockCore m_Core = new DiffDriveClockCore();
        ROSConnection m_Ros;
        bool m_Started;

        public long PublishedCount { get; private set; }
        public double LastPublishedSeconds => m_Core.LastSeconds;

        void Start()
        {
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<ClockMsg>(topic, Mathf.Max(1, publisherQueueSize), false);
            m_Started = true;
            Debug.Log($"[DiffDrive] publish {topic} from Time.fixedTimeAsDouble every physics step");
        }

        void FixedUpdate()
        {
            if (!m_Started)
                return;

            double seconds = m_Core.Sample(Time.fixedTimeAsDouble);

            // Connector は送信スレッドで後からシリアライズするので、毎回新しいメッセージを作る。
            m_Ros.Publish(topic, new ClockMsg(DiffDriveTimeMath.CreateTimeMsg(seconds)));
            PublishedCount++;
        }
    }
}
