// AC-F1-1: /unity_ping（std_msgs/msg/String）を 1Hz で publish する。中身は "ping <連番> <distro>"
// Connector API（v0.7.0 で確認）: RegisterPublisher<T>(topic), Publish(topic, msg)
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.F1
{
    public class UnityPingPublisher : MonoBehaviour
    {
        public string topicName = "/unity_ping";
        public float periodSeconds = 1.0f;

        ROSConnection m_Ros;
        float m_Elapsed;
        int m_Seq;

        void Start()
        {
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<StringMsg>(topicName);
        }

        void Update()
        {
            m_Elapsed += Time.unscaledDeltaTime;
            if (m_Elapsed < periodSeconds) return;
            m_Elapsed -= periodSeconds;
            m_Seq++;
            string distro = F1Config.Instance != null ? F1Config.Instance.Distro : "unknown";
            m_Ros.Publish(topicName, new StringMsg($"ping {m_Seq} {distro}"));
            if (m_Seq <= 3 || m_Seq % 10 == 0)
                F1Config.Log($"unity_ping sent seq={m_Seq} distro={distro} connection_error={m_Ros.HasConnectionError}");
        }
    }
}
