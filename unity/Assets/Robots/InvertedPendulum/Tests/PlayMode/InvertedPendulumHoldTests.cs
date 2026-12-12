// 30-second hold measurement for milestone 4.
// Manual PlayMode test (not run in CI): needs the real balance controller
// (with the qualified kp_pos = 0.06) and a ROS-TCP endpoint running in the
// container, like the milestone 3 live check. Criteria were registered
// before the first run and are not adjusted afterwards:
// window = physics time 2.0 s .. 32.0 s, max |pitch| <= 0.35 rad, |pitch|
// never above 0.50 rad, no NaN, wheels grounded at the end. Pitch is
// asin(-(ROS forward).z) from the base orientation (same sign convention
// as the controller's signed_pitch).
using System.Collections;
using NUnit.Framework;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.TestTools;

namespace Robots.InvertedPendulum.Tests
{
    public sealed class InvertedPendulumHoldTests
    {
        private GameObject _root;
        private GameObject _ground;

        [UnityTest]
        public IEnumerator HoldThirtySeconds()
        {
            Time.fixedDeltaTime = 0.001f; // physics at 1 kHz, matching the Gazebo step (this measurement only)
            Time.maximumDeltaTime = 0.001f; // one physics step per frame so coroutine sampling sees every step
            Physics.defaultSolverIterations = 16;
            Physics.defaultSolverVelocityIterations = 8;
            var ros = ROSConnection.GetOrCreateInstance();
            ros.RosIPAddress = "127.0.0.1";
            ros.RosPort = 10002;

            _ground = new GameObject("ground");
            var collider = _ground.AddComponent<BoxCollider>();
            collider.material = InvertedPendulumBuilder.CreateContactMaterial();
            collider.size = new Vector3(10f, 0.1f, 10f);
            _ground.transform.position = new Vector3(0f, -0.05f, 0f);

            var robot = InvertedPendulumBuilder.Build();
            _root = robot.gameObject;
            var bridge = _root.AddComponent<InvertedPendulumRosBridge>();
            var fixture = _root.AddComponent<InvertedPendulumStartupFixture>();

            var maxAbsPitch = 0f;
            var firstExceed = -1.0;
            var sawNaN = false;
            var samples = 0;
            var guard = 0;
            while (Time.fixedTimeAsDouble < 32.0 && guard++ < 200000)
            {
                yield return new WaitForFixedUpdate();
                var t = Time.fixedTimeAsDouble;
                var fwdRos = InvertedPendulumRosMath.VectorToRos(robot.baseBody.transform.forward);
                var pitch = Mathf.Asin(Mathf.Clamp(-fwdRos.z, -1f, 1f));
                if (float.IsNaN(pitch))
                {
                    sawNaN = true;
                    continue;
                }
                if (t < 2.0)
                {
                    continue;
                }
                samples++;
                maxAbsPitch = Mathf.Max(maxAbsPitch, Mathf.Abs(pitch));
                if (Mathf.Abs(pitch) > 0.50f && firstExceed < 0)
                {
                    firstExceed = t;
                }
            }

            if (!fixture.Released || fixture.ReleaseTime > 2.0)
            {
                Assert.Inconclusive(
                    $"INVALID: fixture release did not happen by the window start (released={fixture.Released}, release_time={fixture.ReleaseTime:F2})");
            }
            var wheelY = robot.leftWheelBody.transform.position.y;
            Debug.Log($"[hold] max_abs_pitch={maxAbsPitch:F3} first_exceed_0.50={(firstExceed < 0 ? -1 : firstExceed):F2} " +
                      $"samples={samples} nan={sawNaN} wheel_y={wheelY:F3} published={bridge.PublishedCount} received={bridge.ReceivedEffortCount}");
            Assert.IsFalse(sawNaN, "pitch went NaN");
            Assert.AreEqual(-1.0, firstExceed, 0.001, "|pitch| exceeded the 0.50 rad fault threshold");
            Assert.LessOrEqual(maxAbsPitch, 0.35f, "max |pitch| over the 2 s..32 s window");
            Assert.That(wheelY, Is.InRange(0.030f, 0.040f), "left wheel not grounded at the end");
        }

        [TearDown]
        public void TearDown()
        {
            if (_root != null)
            {
                Object.DestroyImmediate(_root);
            }
            if (_ground != null)
            {
                Object.DestroyImmediate(_ground);
            }
        }
    }
}
