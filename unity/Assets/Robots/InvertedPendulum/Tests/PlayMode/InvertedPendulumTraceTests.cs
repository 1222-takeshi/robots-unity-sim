// Loop-delay measurement for milestone 5.
// Manual PlayMode measurement registered before the first run:
// after the fixture releases, sample pitch / gyro / commanded effort at
// every physics step for 4 s, then fit effort ~= a*pitch + b*gyro + c
// while shifting the state series by 0..100 ms (5 ms steps); the shift
// with the best R^2 is the loop-delay estimate. Also records the effort
// update interval distribution.
using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.TestTools;

namespace Robots.InvertedPendulum.Tests
{
    public sealed class InvertedPendulumTraceTests
    {
        private GameObject _root;
        private GameObject _ground;

        [UnityTest]
        public IEnumerator TraceFirstSecond()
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

            var pitch = new List<float>();
            var gyro = new List<float>();
            var effort = new List<float>();
            var recvCount = new List<int>();
            var wheelVel = new List<float>();
            var pitchO = new List<float>();
            var releasedAt = -1;
            var guard = 0;
            while (!fixture.Released && guard++ < 4000)
            {
                yield return new WaitForFixedUpdate();
                var fwdRos0 = InvertedPendulumRosMath.VectorToRos(robot.baseBody.transform.forward);
                pitch.Add(Mathf.Asin(Mathf.Clamp(-fwdRos0.z, -1f, 1f)));
                var omegaBody0 = Quaternion.Inverse(robot.baseBody.transform.rotation)
                                * robot.baseBody.angularVelocity;
                gyro.Add(InvertedPendulumRosMath.AngularVelocityToRos(omegaBody0).y);
                effort.Add(bridge.LastEffortLeft);
                recvCount.Add(bridge.ReceivedEffortCount);
                InvertedPendulumRosMath.OrientationToRos(robot.baseBody.transform.rotation, out double ox, out double oy, out double oz, out double ow);
                pitchO.Add((float)System.Math.Asin(System.Math.Clamp(2 * (ow * oy - oz * ox), -1, 1)));
                wheelVel.Add(InvertedPendulumRosMath.WheelVelocityRos(robot.leftWheelBody.jointVelocity[0]));
            }
            Assert.IsTrue(fixture.Released, "fixture never released; cannot measure the loop delay");
            releasedAt = pitch.Count;

            var endT = Time.fixedTimeAsDouble + 4.0;
            guard = 0;
            while (Time.fixedTimeAsDouble < endT && guard++ < 4000)
            {
                yield return new WaitForFixedUpdate();
                var fwdRos = InvertedPendulumRosMath.VectorToRos(robot.baseBody.transform.forward);
                pitch.Add(Mathf.Asin(Mathf.Clamp(-fwdRos.z, -1f, 1f)));
                var omegaBody = Quaternion.Inverse(robot.baseBody.transform.rotation)
                                * robot.baseBody.angularVelocity;
                gyro.Add(InvertedPendulumRosMath.AngularVelocityToRos(omegaBody).y);
                effort.Add(bridge.LastEffortLeft);
                recvCount.Add(bridge.ReceivedEffortCount);
                InvertedPendulumRosMath.OrientationToRos(robot.baseBody.transform.rotation, out double ox, out double oy, out double oz, out double ow);
                pitchO.Add((float)System.Math.Asin(System.Math.Clamp(2 * (ow * oy - oz * ox), -1, 1)));
                wheelVel.Add(InvertedPendulumRosMath.WheelVelocityRos(robot.leftWheelBody.jointVelocity[0]));
            }

            var n = pitch.Count;
            Assert.Greater(n, 200, "too few samples");
            Debug.Log($"[trace] releasedAt index={releasedAt}");
            var sb = new System.Text.StringBuilder();
            for (var i2 = 0; i2 < n && i2 < releasedAt + 3000; i2 += 10)
            {
                sb.Append($"[trace] {i2 * Time.fixedDeltaTime:F2} {pitch[i2]:F3} {pitchO[i2]:F3} {gyro[i2]:F3} {effort[i2]:F3} {wheelVel[i2]:F2} {(i2 >= releasedAt ? "R" : "")}\n");
            }
            Debug.Log(sb.ToString());
        }

        private static double FitR2(List<float> pitch, List<float> gyro, List<float> effort, int shift)
        {
            double spp = 0, sgg = 0, spg = 0, sp = 0, sg = 0, sep = 0, seg = 0, se = 0, see = 0;
            var m = pitch.Count - shift;
            if (m < 50)
            {
                return double.NegativeInfinity;
            }
            for (var i = 0; i < m; i++)
            {
                double p = pitch[i], g = gyro[i], e = effort[i + shift];
                spp += p * p; sgg += g * g; spg += p * g; sp += p; sg += g;
                sep += p * e; seg += g * e; se += e; see += e * e;
            }
            // Normal equations for [a b c] with design columns (p, g, 1).
            double[,] a =
            {
                { spp, spg, sp },
                { spg, sgg, sg },
                { sp, sg, m },
            };
            double[] bvec = { sep, seg, se };
            if (!Solve3(a, bvec, out var x))
            {
                return double.NegativeInfinity;
            }
            var ssRes = see - (x[0] * sep + x[1] * seg + x[2] * se);
            var mean = se / m;
            var ssTot = see - m * mean * mean;
            if (ssTot <= 1e-12)
            {
                return double.NegativeInfinity;
            }
            return 1.0 - ssRes / ssTot;
        }

        private static bool Solve3(double[,] a, double[] b, out double[] x)
        {
            x = new double[3];
            var det = a[0, 0] * (a[1, 1] * a[2, 2] - a[1, 2] * a[2, 1])
                    - a[0, 1] * (a[1, 0] * a[2, 2] - a[1, 2] * a[2, 0])
                    + a[0, 2] * (a[1, 0] * a[2, 1] - a[1, 1] * a[2, 0]);
            if (System.Math.Abs(det) < 1e-12)
            {
                return false;
            }
            for (var col = 0; col < 3; col++)
            {
                var mCopy = (double[,])a.Clone();
                for (var row = 0; row < 3; row++)
                {
                    mCopy[row, col] = b[row];
                }
                var d = mCopy[0, 0] * (mCopy[1, 1] * mCopy[2, 2] - mCopy[1, 2] * mCopy[2, 1])
                      - mCopy[0, 1] * (mCopy[1, 0] * mCopy[2, 2] - mCopy[1, 2] * mCopy[2, 0])
                      + mCopy[0, 2] * (mCopy[1, 0] * mCopy[2, 1] - mCopy[1, 1] * mCopy[2, 0]);
                x[col] = d / det;
            }
            return true;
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
