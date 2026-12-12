// Live connection check for milestone 3.
// NOT a CI test: it needs the real balance controller and a ROS-TCP endpoint
// running (container ip_ros_test, host port 10002). Run it manually with
// -testFilter Robots.InvertedPendulum.Tests.InvertedPendulumLiveConnectionTests.
// It verifies the connection only: /imu and /joint_states are published and
// effort commands from the real controller come back. How long the robot
// balances is milestones 4-5, not judged here.
using System.Collections;
using NUnit.Framework;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.TestTools;

namespace Robots.InvertedPendulum.Tests
{
    public sealed class InvertedPendulumLiveConnectionTests
    {
        private GameObject _root;
        private GameObject _ground;

        [UnityTest]
        public IEnumerator LiveLoopWithRealController()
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

            var waited = 0f;
            while (waited < 30f && bridge.ReceivedEffortCount == 0)
            {
                yield return new WaitForSeconds(0.5f);
                waited += 0.5f;
            }

            Debug.Log($"[live] published={bridge.PublishedCount} receivedEffort={bridge.ReceivedEffortCount} waited={waited:F1}s");
            Assert.GreaterOrEqual(bridge.PublishedCount, 100, "Unity should be publishing /imu and /joint_states");
            Assert.Greater(bridge.ReceivedEffortCount, 0,
                "no effort command arrived from the real controller within 30 s");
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
