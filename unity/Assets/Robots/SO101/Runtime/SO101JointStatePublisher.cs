// /joint_states（sensor_msgs/msg/JointState）に 6 関節の name・position [rad]・velocity [rad/s]・effort [N·m] を出す。
// FixedUpdate で数え、rateHz（既定 50 Hz）になるステップごとに出す（0.005 s なら 4 ステップごと）。最初の物理ステップから出す。
// 内容: sensor_msgs/JointState、name は URDF の関節名のまま、position [rad]、velocity [rad/s]、
// effort [N·m]、header.frame_id は空、トピック名は設定で変えられる。
// header.stamp の既定は WallClock（UNIX 時刻）。/clock が入ったら PhysicsTime（Time.fixedTimeAsDouble、Play 開始で 0）に切り替え、
// ROS 側は use_sim_time:=true にする。
using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.SO101
{
    public enum SO101StampSource { PhysicsTime, WallClock }

    [RequireComponent(typeof(SO101Arm))]
    public class SO101JointStatePublisher : MonoBehaviour
    {
        [Tooltip("出すトピック。ros2_control に移るときは /robot_joint_states")] public string topic = "/joint_states";
        [Tooltip("名前空間の接頭辞（例 /arm）。空なら付けない")] public string topicNamespace = "";
        [Tooltip("publish の周期 [Hz]")] public float rateHz = 50f;
        [Tooltip("header.stamp の時刻源。/clock が入るまでは WallClock、入ったら PhysicsTime（ROS 側 use_sim_time と合わせる）")] public SO101StampSource stampSource = SO101StampSource.WallClock;
        [Tooltip("effort 欄を埋める（ArticulationBody.driveForce）")] public bool publishEffort = true;

        public string ResolvedTopic { get; private set; }
        public long PublishedCount { get; private set; }

        SO101Arm m_Arm;
        ROSConnection m_Ros;
        bool m_Started;
        int m_StepsPerPublish = 1;
        long m_Step;

        void Awake() { m_Arm = GetComponent<SO101Arm>(); }

        void Start()
        {
            ResolvedTopic = SO101JointMath.ResolveTopic(topicNamespace, topic);
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<JointStateMsg>(ResolvedTopic);
            m_StepsPerPublish = SO101JointMath.StepsPerPublish(rateHz, Time.fixedDeltaTime);
            m_Started = true;
            Debug.Log($"[SO101] publish {ResolvedTopic} every {m_StepsPerPublish} steps ({1.0 / (m_StepsPerPublish * Time.fixedDeltaTime):F1} Hz)");
        }

        void FixedUpdate()
        {
            if (!m_Started || !m_Arm.Ready) return;
            if (m_Step++ % m_StepsPerPublish != 0) return;
            double t = stampSource == SO101StampSource.PhysicsTime
                ? Time.fixedTimeAsDouble
                : (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;
            SO101JointMath.ToRosTime(t, out int sec, out uint nsec);
            int n = SO101JointMath.JointCount;
            // Connector は送信スレッドで後からシリアライズするので、毎回新しいメッセージを作る（使い回すと送信前に値が変わる）
            var msg = new JointStateMsg
            {
                header = new HeaderMsg { frame_id = "", stamp = new TimeMsg(sec, nsec) },
                name = SO101JointMath.JointNames, // 呼ぶたびに新しい配列
                position = new double[n],
                velocity = new double[n],
                effort = publishEffort ? new double[n] : Array.Empty<double>(),
            };
            for (int i = 0; i < n; i++)
            {
                msg.position[i] = m_Arm.PositionRad(i);
                msg.velocity[i] = m_Arm.VelocityRad(i);
                if (publishEffort) msg.effort[i] = m_Arm.EffortNm(i);
            }
            m_Ros.Publish(ResolvedTopic, msg);
            PublishedCount++;
        }
    }
}
