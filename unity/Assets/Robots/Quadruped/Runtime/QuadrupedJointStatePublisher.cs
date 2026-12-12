// /joint_states (sensor_msgs/JointState) を出す。関節の並びは QuadrupedJointMath.JointNames。
// 契約は設計文書 §4.2（/joint_states は 50 Hz が目安）。
// 実機側（quadruped_hardware）の /joint_states は指令とモデル推定（実測ではない）であり、
// シム側のこの値は物理の真値である点が違う。どちらも meta 側で区別する前提（設計文書 §5）。
using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

namespace Robots.Quadruped
{
    public enum QuadrupedStampSource { PhysicsTime, WallClock }

    public class QuadrupedJointStatePublisher : MonoBehaviour
    {
        [Tooltip("ROS 側のトピック名（名前空間は topicNamespace で前に付ける）")] public string stateTopic = "/joint_states";
        [Tooltip("トピック名の前に付ける名前空間（空なら付けない）")] public string topicNamespace = "";
        [Tooltip("出す間隔 [Hz]（契約 §4.2 の目安は 50）")] public float rateHz = 50f;
        [Tooltip("header.stamp の元。WallClock = 実時間（既定）、PhysicsTime = Time.time（/clock がある系で使う）")]
        public QuadrupedStampSource stampSource = QuadrupedStampSource.WallClock;

        QuadrupedRobot robot;
        ROSConnection ros;
        string[] names;
        int step;
        int stepsPerPublish = 10;

        public int PublishedCount { get; private set; }

        void Start()
        {
            robot = GetComponentInParent<QuadrupedRobot>();
            if (robot == null)
            {
                Debug.LogError("[Quadruped] QuadrupedRobot が見つかりません。/joint_states を出しません。");
                enabled = false;
                return;
            }
            names = QuadrupedJointMath.JointNames;
            stepsPerPublish = QuadrupedJointMath.StepsPerPublish(rateHz, Time.fixedDeltaTime);
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<JointStateMsg>(QuadrupedJointMath.ResolveTopic(topicNamespace, stateTopic));
        }

        void FixedUpdate()
        {
            if (robot == null || robot.Map == null) return;
            if (++step % stepsPerPublish != 0) return;
            int n = QuadrupedJointMath.JointCount;
            var pos = new double[n];
            var vel = new double[n];
            var eff = new double[n];
            for (int i = 0; i < n; i++)
            {
                pos[i] = robot.PositionRad(i);
                vel[i] = robot.VelocityRad(i);
                eff[i] = robot.EffortNm(i);
            }
            double stampSec = stampSource == QuadrupedStampSource.PhysicsTime
                ? Time.timeAsDouble
                : (DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds;
            QuadrupedJointMath.ToRosTime(stampSec, out int sec, out uint nsec);
            // メッセージは送信スレッドで後からシリアライズされるため、使い回さず毎回新しいものを渡す。
            var msg = new JointStateMsg(
                new HeaderMsg { stamp = new RosMessageTypes.BuiltinInterfaces.TimeMsg { sec = sec, nanosec = nsec }, frame_id = "" },
                names, pos, vel, eff);
            ros.Publish(QuadrupedJointMath.ResolveTopic(topicNamespace, stateTopic), msg);
            PublishedCount++;
        }
    }
}
