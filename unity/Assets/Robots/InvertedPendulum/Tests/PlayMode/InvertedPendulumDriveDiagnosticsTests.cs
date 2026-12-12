// Drive-chain diagnostics for milestone 5 round 2.
// Manual PlayMode measurement (not a pass/fail test of balance): after the
// fixture releases, it samples the commanded effort, the bridge's target
// wheel velocity, the measured wheel velocity, and the pitch for 4 s, then
// logs the discriminator numbers registered in advance:
//   saturation share of the effort, target-velocity clamp share, and the
//   mean |target - measured| wheel velocity error.
using System.Collections;
using NUnit.Framework;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.TestTools;

namespace Robots.InvertedPendulum.Tests
{
    public sealed class InvertedPendulumDriveDiagnosticsTests
    {
        private GameObject _root;
        private GameObject _ground;

        [UnityTest]
        public IEnumerator SampleDriveChainAfterRelease()
        {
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

            var guard = 0;
            while (!fixture.Released && guard++ < 4000)
            {
                yield return new WaitForFixedUpdate();
            }
            Assert.IsTrue(fixture.Released, "fixture never released; cannot sample the drive chain");

            var samples = 0;
            var saturated = 0;
            var clamped = 0;
            var trackErrSum = 0.0;
            var pitchFirst = 0f;
            var pitchLast = 0f;
            var endT = Time.fixedTimeAsDouble + 4.0;
            guard = 0;
            while (Time.fixedTimeAsDouble < endT && guard++ < 4000)
            {
                yield return new WaitForFixedUpdate();
                var effort = bridge.LastEffortLeft;
                var target = bridge.TargetVelocityLeftRad;
                var measured = InvertedPendulumRosMath.WheelVelocityRos(robot.leftWheelBody.jointVelocity[0]);
                var fwdRos = InvertedPendulumRosMath.VectorToRos(robot.baseBody.transform.forward);
                var pitch = Mathf.Asin(Mathf.Clamp(-fwdRos.z, -1f, 1f));
                if (samples == 0)
                {
                    pitchFirst = pitch;
                }
                pitchLast = pitch;
                samples++;
                if (Mathf.Abs(effort) >= 0.499f)
                {
                    saturated++;
                }
                if (Mathf.Abs(target) >= 29.9f)
                {
                    clamped++;
                }
                trackErrSum += Mathf.Abs(target - measured);
            }

            Debug.Log($"[diag] samples={samples} effort_saturation={(samples > 0 ? (float)saturated / samples : 0f):F3} " +
                      $"target_clamp={(samples > 0 ? (float)clamped / samples : 0f):F3} " +
                      $"mean_track_err_rad_s={(samples > 0 ? trackErrSum / samples : 0.0):F3} " +
                      $"pitch_first={pitchFirst:F3} pitch_last={pitchLast:F3} release_t={fixture.ReleaseTime:F2}");
            Assert.Greater(samples, 100, "too few samples collected");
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
