using System.Collections;
using System.Collections.Generic;
using NUnit.Framework;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.TestTools;

namespace Robots.InvertedPendulum.Tests
{
    // Manual PlayMode harness : open-loop torque pulse response.
    // The robot spawns held (immovable), is released manually at physics
    // t=0.30, and a clock-driven publisher applies +0.10 Nm during
    // [0.30, 0.50] (pulse run) or nothing (no-pulse run). Samples pitch
    // and wheel velocity every physics step.
    public class InvertedPendulumPulseTests
    {
        [UnityTest]
        public IEnumerator PulseResponse()
        {
            Time.fixedDeltaTime = 0.001f;
            Time.maximumDeltaTime = 0.001f;
            Physics.defaultSolverIterations = 16;
            Physics.defaultSolverVelocityIterations = 8;
            var ros = ROSConnection.GetOrCreateInstance();
            ros.RosIPAddress = "127.0.0.1";
            ros.RosPort = 10002;

            var ground = new GameObject("Ground");
            var bc = ground.AddComponent<BoxCollider>();
            bc.size = new Vector3(10f, 0.1f, 10f);
            ground.transform.position = new Vector3(0f, -0.05f, 0f);

            var robot = InvertedPendulumBuilder.Build();
            var bridge = robot.gameObject.AddComponent<InvertedPendulumRosBridge>();
            robot.baseBody.immovable = true;

            var ts = new List<float>();
            var pitch = new List<float>();
            var wheel = new List<float>();
            var eff = new List<float>();
            var pos = new List<float>();
            bool released = false;
            int guard = 0;
            while (Time.fixedTimeAsDouble < 1.30 && guard++ < 100000)
            {
                yield return new WaitForFixedUpdate();
                double t = Time.fixedTimeAsDouble;
                if (!released && t >= 0.30)
                {
                    robot.baseBody.immovable = false;
                    released = true;
                }
                var fwd = InvertedPendulumRosMath.VectorToRos(robot.baseBody.transform.forward);
                ts.Add((float)t);
                pitch.Add(Mathf.Asin(Mathf.Clamp(-fwd.z, -1f, 1f)));
                wheel.Add(InvertedPendulumRosMath.WheelVelocityRos(robot.leftWheelBody.jointVelocity[0]));
                eff.Add(bridge.LastEffortLeft);
                pos.Add(robot.baseBody.transform.position.z);
            }
            for (int i = 0; i < ts.Count; i += 10)
                Debug.Log($"[pulse] {ts[i]:F2} {pitch[i]:F3} {eff[i]:F3} {wheel[i]:F2} {pos[i]:F3}");
            Debug.Log($"[pulse] samples={ts.Count}");
            Object.Destroy(ground);
        }
    }
}
