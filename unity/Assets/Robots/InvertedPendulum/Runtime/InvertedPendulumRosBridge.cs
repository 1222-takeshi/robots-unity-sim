// ROS-TCP 経由でコントローラとつなぐ橋渡し。
// 物理ステップごとに /imu と /joint_states を出し、左右のトルク指令を受けて
// 車輪ドライブの目標速度へ反映する。変換は InvertedPendulumRosMath に寄せる。
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.InvertedPendulum
{
    [RequireComponent(typeof(InvertedPendulumRobot))]
    public class InvertedPendulumRosBridge : MonoBehaviour
    {
        InvertedPendulumRobot m_Robot;
        ROSConnection m_Ros;
        float m_EffortL, m_EffortR;
        float m_TargetVelL, m_TargetVelR;
        Vector3 m_PrevVelocity;
        bool m_HasPrevVelocity;
        public int PublishedCount { get; private set; }
        public float LastEffortLeft => m_EffortL;
        public float LastEffortRight => m_EffortR;
        public float TargetVelocityLeftRad => m_TargetVelL;
        public float TargetVelocityRightRad => m_TargetVelR;
        public int ReceivedEffortCount { get; private set; }

        void Start()
        {
            m_Robot = GetComponent<InvertedPendulumRobot>();
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<ImuMsg>(InvertedPendulumRosMath.ImuTopic);
            m_Ros.RegisterPublisher<JointStateMsg>(InvertedPendulumRosMath.JointStatesTopic);
            m_Ros.RegisterPublisher<RosMessageTypes.Rosgraph.ClockMsg>(InvertedPendulumRosMath.ClockTopic);
            m_Ros.Subscribe<Float64MultiArrayMsg>(InvertedPendulumRosMath.LeftEffortTopic, OnLeftEffort);
            m_Ros.Subscribe<Float64MultiArrayMsg>(InvertedPendulumRosMath.RightEffortTopic, OnRightEffort);
            Debug.Log("[InvertedPendulum] ROS bridge up: publish " + InvertedPendulumRosMath.ImuTopic + ", "
                + InvertedPendulumRosMath.JointStatesTopic + "; subscribe effort commands");
        }

        void OnLeftEffort(Float64MultiArrayMsg msg)
        {
            if (msg.data != null && msg.data.Length > 0) { m_EffortL = (float)msg.data[0]; ReceivedEffortCount++; }
        }

        void OnRightEffort(Float64MultiArrayMsg msg)
        {
            if (msg.data != null && msg.data.Length > 0) { m_EffortR = (float)msg.data[0]; ReceivedEffortCount++; }
        }

        void FixedUpdate()
        {
            if (m_Robot == null || m_Robot.baseBody == null) return;
            float dt = Time.fixedDeltaTime;

            // トルク指令 -> 目標速度 (rad/s) -> ドライブ (deg/s)
            // 積分は毎ステップ実測の車輪速度から始める (アンカー)。積分を保持し続けると
            // 小さなトルクでも目標速度が上限まで走り切り、釣り合いが取れない
            // (2026-11-26 の切り分けで上限張り付き 100% を確認)。
            float wheelRosL = InvertedPendulumRosMath.WheelVelocityRos(m_Robot.leftWheelBody.jointVelocity[0]);
            float wheelRosR = InvertedPendulumRosMath.WheelVelocityRos(m_Robot.rightWheelBody.jointVelocity[0]);
            float appliedL = m_EffortL - InvertedPendulumRosMath.WheelJointViscousDamping * wheelRosL;
            float appliedR = m_EffortR - InvertedPendulumRosMath.WheelJointViscousDamping * wheelRosR;
            m_TargetVelL = InvertedPendulumRosMath.IntegrateEffort(wheelRosL, appliedL, dt);
            m_TargetVelR = InvertedPendulumRosMath.IntegrateEffort(wheelRosR, appliedR, dt);
            ApplyEffortAsTorque(m_Robot.leftWheelBody, appliedL, m_TargetVelL);
            ApplyEffortAsTorque(m_Robot.rightWheelBody, appliedR, m_TargetVelR);

            double t = Time.fixedTimeAsDouble;
            InvertedPendulumRosMath.ToRosTime(t, out int sec, out uint nsec);
            var stamp = new TimeMsg(sec, nsec);
            m_Ros.Publish(InvertedPendulumRosMath.ClockTopic, new RosMessageTypes.Rosgraph.ClockMsg(stamp));
            // Sensor publication at 100 Hz, matching the Gazebo rates
            // (IMU sensor update_rate 100, ros2_control update_rate 100).
            // Publishing at the 1 kHz physics rate changes how the
            // controller's per-message processing behaves .
            if (PublishedCount % 10 == 0)
            {
                PublishImu(stamp);
                PublishJointStates(stamp);
            }
            PublishedCount++;
        }

        // Apply the commanded torque through the velocity drive by capping
        // the drive torque at |effort| every step and aiming the target far
        // in the commanded direction. The wheel velocity then responds
        // through the real dynamics (as with Gazebo's torque source)
        // instead of being kinematically imposed, which had made the
        // wheel position/velocity feedback path act instantaneously and
        // destabilised the loop (2026-11-26: pitch-only loop was stable
        // at 0.000-0.002 rad with the position gains at zero).
        static void ApplyEffortAsTorque(ArticulationBody body, float effortNm, float targetRadPerSec)
        {
            var drive = body.xDrive;
            drive.stiffness = 0f;
            drive.damping = 100f;
            // Cap the drive torque at the commanded torque, and aim at the
            // anchored target (measured + torque increment). The target is
            // not imposed: with the torque capped, the wheel velocity
            // responds through the coupled dynamics.
            drive.forceLimit = Mathf.Abs(effortNm);
            drive.targetVelocity = InvertedPendulumRosMath.TargetVelocityToUnityDriveDeg(targetRadPerSec);
            body.xDrive = drive;
        }

        void PublishImu(TimeMsg stamp)
        {
            var body = m_Robot.baseBody;
            InvertedPendulumRosMath.OrientationToRos(body.transform.rotation, out double ox, out double oy, out double oz, out double ow);
            // 角速度: ワールド (Unity) -> 本体座標 (Unity) -> ROS
            Vector3 angularWorld = body.angularVelocity;
            Vector3 angularBody = Quaternion.Inverse(body.transform.rotation) * angularWorld;
            Vector3 gyroRos = InvertedPendulumRosMath.AngularVelocityToRos(angularBody);
            // 加速度: 速度の差分から比力を作る (重力を差し引く)
            Vector3 velocity = body.velocity;
            Vector3 accelWorld = m_HasPrevVelocity && Time.fixedDeltaTime > 0f
                ? (velocity - m_PrevVelocity) / Time.fixedDeltaTime - Physics.gravity
                : Vector3.zero;
            m_PrevVelocity = velocity;
            m_HasPrevVelocity = true;
            Vector3 accelBody = Quaternion.Inverse(body.transform.rotation) * accelWorld;
            Vector3 accelRos = InvertedPendulumRosMath.VectorToRos(accelBody);

            var msg = new ImuMsg
            {
                header = new HeaderMsg { frame_id = InvertedPendulumRosMath.ImuFrameId, stamp = stamp },
                orientation = new QuaternionMsg(ox, oy, oz, ow),
                angular_velocity = new Vector3Msg(gyroRos.x, gyroRos.y, gyroRos.z),
                linear_acceleration = new Vector3Msg(accelRos.x, accelRos.y, accelRos.z),
            };
            m_Ros.Publish(InvertedPendulumRosMath.ImuTopic, msg);
        }

        void PublishJointStates(TimeMsg stamp)
        {
            var msg = new JointStateMsg
            {
                header = new HeaderMsg { frame_id = "", stamp = stamp },
                name = (string[])InvertedPendulumRosMath.JointNames.Clone(),
                position = new double[2],
                velocity = new double[2],
                effort = new double[2],
            };
            msg.position[0] = InvertedPendulumRosMath.WheelPositionRos(m_Robot.leftWheelBody.jointPosition[0]);
            msg.position[1] = InvertedPendulumRosMath.WheelPositionRos(m_Robot.rightWheelBody.jointPosition[0]);
            msg.velocity[0] = InvertedPendulumRosMath.WheelVelocityRos(m_Robot.leftWheelBody.jointVelocity[0]);
            msg.velocity[1] = InvertedPendulumRosMath.WheelVelocityRos(m_Robot.rightWheelBody.jointVelocity[0]);
            msg.effort[0] = m_EffortL;
            msg.effort[1] = m_EffortR;
            m_Ros.Publish(InvertedPendulumRosMath.JointStatesTopic, msg);
        }
    }
}
