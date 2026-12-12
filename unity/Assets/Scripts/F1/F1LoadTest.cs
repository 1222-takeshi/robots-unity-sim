// AC-F1-4（任意・時間があれば）: 60 秒の負荷試験
//   Unity -> ROS: /clock 200Hz（rosgraph_msgs/Clock）、/imu 100Hz（sensor_msgs/Imu）、/joint_states 100Hz（sensor_msgs/JointState）
//   ROS -> Unity: /left_wheel_effort_controller/commands と /right_wheel_effort_controller/commands（std_msgs/Float64MultiArray、各 100Hz）
// /f1/control に "load_start" で開始、"load_stop" または durationSeconds 経過で終了し、"[F1] load_result ..." を出す。
// 送信は FixedUpdate（fixedDeltaTime = 0.005）。FixedUpdate は描画フレームごとにまとめて実行されるので、
// 実時間での到着間隔はばらつく（NFR-F3-5）。ここでは件数（欠落）と平均レートを見る。
// F3 の本実装（/clock・IMU など）の代わりではない。値はダミー（静止・重力のみ）。
using RosMessageTypes.Rosgraph;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.F1
{
    public class F1LoadTest : MonoBehaviour
    {
        public float durationSeconds = 60f;
        public float physicsDt = 0.005f;
        public string leftTopic = "/left_wheel_effort_controller/commands";
        public string rightTopic = "/right_wheel_effort_controller/commands";

        ROSConnection m_Ros;
        bool m_Running;
        float m_PrevFixedDt;
        long m_Step;
        double m_StartReal;
        int m_SentClock, m_SentImu, m_SentJs, m_RecvLeft, m_RecvRight;
        bool m_Registered;

        void Start()
        {
            m_Ros = ROSConnection.GetOrCreateInstance();
            F1Config.ControlReceived += cmd =>
            {
                if (cmd == "load_start") Begin();
                else if (cmd == "load_stop") End("control");
            };
        }

        void Begin()
        {
            if (m_Running) return;
            if (!m_Registered)
            {
                m_Ros.RegisterPublisher<ClockMsg>("/clock");
                m_Ros.RegisterPublisher<ImuMsg>("/imu");
                m_Ros.RegisterPublisher<JointStateMsg>("/joint_states");
                m_Ros.Subscribe<Float64MultiArrayMsg>(leftTopic, _ => { if (m_Running) m_RecvLeft++; });
                m_Ros.Subscribe<Float64MultiArrayMsg>(rightTopic, _ => { if (m_Running) m_RecvRight++; });
                m_Registered = true;
            }
            m_PrevFixedDt = Time.fixedDeltaTime;
            Time.fixedDeltaTime = physicsDt;
            m_Step = 0;
            m_SentClock = m_SentImu = m_SentJs = m_RecvLeft = m_RecvRight = 0;
            m_StartReal = Time.realtimeSinceStartupAsDouble;
            m_Running = true;
            F1Config.Log($"load_start distro={Distro} physics_dt={physicsDt}");
        }

        void FixedUpdate()
        {
            if (!m_Running) return;
            m_Step++;
            var stamp = F1Time.FromSeconds(m_Step * (double)physicsDt);
            m_Ros.Publish("/clock", new ClockMsg(stamp));
            m_SentClock++;
            if (m_Step % 2 == 0)
            {
                var imu = new ImuMsg
                {
                    header = F1Time.Header(stamp, "imu_link"),
                    orientation = new RosMessageTypes.Geometry.QuaternionMsg(0, 0, 0, 1),
                    linear_acceleration = new RosMessageTypes.Geometry.Vector3Msg(0, 0, 9.81)
                };
                m_Ros.Publish("/imu", imu);
                m_SentImu++;
                var js = new JointStateMsg(F1Time.Header(stamp, ""), new[] { "left_wheel_joint", "right_wheel_joint" },
                    new double[] { 0, 0 }, new double[] { 0, 0 }, new double[] { 0, 0 });
                m_Ros.Publish("/joint_states", js);
                m_SentJs++;
            }
            if (Time.realtimeSinceStartupAsDouble - m_StartReal >= durationSeconds) End("duration");
        }

        void End(string why)
        {
            if (!m_Running) return;
            m_Running = false;
            Time.fixedDeltaTime = m_PrevFixedDt;
            double dur = Time.realtimeSinceStartupAsDouble - m_StartReal;
            string line = $"load_result distro={Distro} reason={why} duration_s={dur:F2} sim_time_s={m_Step * (double)physicsDt:F2} " +
                          $"sent_clock={m_SentClock} sent_imu={m_SentImu} sent_joint_states={m_SentJs} " +
                          $"recv_left={m_RecvLeft} recv_right={m_RecvRight} " +
                          $"rate_clock_hz={m_SentClock / dur:F1} rate_imu_hz={m_SentImu / dur:F1} " +
                          $"rate_left_hz={m_RecvLeft / dur:F1} rate_right_hz={m_RecvRight / dur:F1}";
            F1Config.Log(line);
            F1Config.Instance?.AppendEval($"unity_load_{Distro}.log", line);
        }

        static string Distro => F1Config.Instance != null ? F1Config.Instance.Distro : "unknown";
    }
}
