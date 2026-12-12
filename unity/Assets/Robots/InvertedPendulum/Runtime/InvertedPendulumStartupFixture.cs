// Startup fixture for the inverted pendulum (milestone 5): the Unity counterpart of the Gazebo fixture. The base is
// held immovable from the start; the fixture watches the controller's
// diagnostics and releases the base once the ReleaseDecider's conditions
// hold (controller ACTIVE under active_control, held pitch in tolerance,
// gyro quiet). Release time and pitch are recorded for the measurement.
using RosMessageTypes.Diagnostic;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.InvertedPendulum
{
    [RequireComponent(typeof(InvertedPendulumRobot))]
    public sealed class InvertedPendulumStartupFixture : MonoBehaviour
    {
        private InvertedPendulumRobot _robot;
        private readonly ReleaseDecider _decider = new ReleaseDecider();

        public bool Released { get; private set; }
        public double ReleaseTime { get; private set; } = -1.0;
        public double PitchAtRelease { get; private set; } = double.NaN;

        private void Start()
        {
            _robot = GetComponent<InvertedPendulumRobot>();
            _robot.baseBody.immovable = true;
            ROSConnection.GetOrCreateInstance().Subscribe<DiagnosticArrayMsg>(
                InvertedPendulumRosMath.DiagnosticsTopic, OnDiagnostics);
        }

        private void OnDiagnostics(DiagnosticArrayMsg msg)
        {
            foreach (var status in msg.status)
            {
                var values = new System.Collections.Generic.KeyValuePair<string, string>[status.values.Length];
                for (var i = 0; i < status.values.Length; i++)
                {
                    values[i] = new System.Collections.Generic.KeyValuePair<string, string>(
                        status.values[i].key, status.values[i].value);
                }
                if (ReleaseDecider.TryParseStatus(values, out var state, out var gate, out var pitch))
                {
                    _decider.FeedDiagnostics(state, gate, pitch);
                }
            }
        }

        private void FixedUpdate()
        {
            if (Released || _robot == null)
            {
                return;
            }
            // Body-frame angular velocity, ROS y component (same mapping the
            // bridge uses for the IMU it publishes).
            var omegaBody = Quaternion.Inverse(_robot.baseBody.transform.rotation)
                            * _robot.baseBody.angularVelocity;
            _decider.FeedGyro(Time.fixedTimeAsDouble, InvertedPendulumRosMath.AngularVelocityToRos(omegaBody).y);
            if (_decider.ShouldRelease)
            {
                _robot.baseBody.immovable = false;
                Released = true;
                ReleaseTime = Time.fixedTimeAsDouble;
                PitchAtRelease = _decider.LastPitch;
                Debug.Log($"[fixture] released at t={ReleaseTime:F2} pitch={PitchAtRelease:F3}");
            }
        }
    }
}
