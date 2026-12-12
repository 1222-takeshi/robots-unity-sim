// AC-F1-2: /cmd_vel（geometry_msgs/msg/Twist）を受けて Console と画面（HUD）に出す。
// 直近10秒の受信件数を数え、毎秒 "[F1] cmd_vel_window ..." を出す（合格: 10Hz で 95 件以上）。
// Connector API（v0.7.0 で確認）: Subscribe<T>(topic, Action<T>)。コールバックはメインスレッド（ROSConnection.Update）で呼ばれる
using System.Collections.Generic;
using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.F1
{
    public class CmdVelSubscriber : MonoBehaviour
    {
        public string topicName = "/cmd_vel";
        public float windowSeconds = 10f;
        public bool showOnScreen = true;

        readonly Queue<double> m_Times = new Queue<double>();
        TwistMsg m_Last;
        int m_Total;
        int m_MaxWindow;
        double m_NextReport;

        void Start()
        {
            ROSConnection.GetOrCreateInstance().Subscribe<TwistMsg>(topicName, OnTwist);
        }

        void OnTwist(TwistMsg msg)
        {
            double now = Time.realtimeSinceStartupAsDouble;
            m_Last = msg;
            m_Total++;
            m_Times.Enqueue(now);
            Trim(now);
            if (m_Times.Count > m_MaxWindow) m_MaxWindow = m_Times.Count;
            if (m_Total <= 3 || m_Total % 10 == 0)
                F1Config.Log($"cmd_vel recv n={m_Total} linear.x={msg.linear.x:F3} linear.y={msg.linear.y:F3} linear.z={msg.linear.z:F3} " +
                             $"angular.x={msg.angular.x:F3} angular.y={msg.angular.y:F3} angular.z={msg.angular.z:F3}");
        }

        void Trim(double now)
        {
            while (m_Times.Count > 0 && now - m_Times.Peek() > windowSeconds) m_Times.Dequeue();
        }

        void Update()
        {
            double now = Time.realtimeSinceStartupAsDouble;
            if (now < m_NextReport || m_Total == 0) return;
            m_NextReport = now + 1.0;
            Trim(now);
            F1Config.Log($"cmd_vel_window total={m_Total} last_{windowSeconds:F0}s={m_Times.Count} max_{windowSeconds:F0}s={m_MaxWindow}");
        }

        void OnGUI()
        {
            if (!showOnScreen) return;
            string body = m_Last == null
                ? $"{topicName}: (まだ受信していません)"
                : $"{topicName}: lin.x={m_Last.linear.x:F3} ang.z={m_Last.angular.z:F3}  total={m_Total}  last{windowSeconds:F0}s={m_Times.Count}  max={m_MaxWindow}";
            GUI.Label(new Rect(10, Screen.height - 50, 900, 22), body);
        }
    }
}
