// 倒立台車の物理の煙テスト (PlayMode)。マイルストーン 2 の検証項目 2 に対応:
// (a) 車輪が地面に接したまま沈み込み・浮きがない (b) 制御なしでは倒れる
// (c) 数値が発散しない (d) 車輪へ回転指令を与えると回る
using System.Collections;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

namespace Robots.InvertedPendulum.Tests
{
    public class InvertedPendulumPhysicsTests
    {
        GameObject ground;
        InvertedPendulumRobot robot;

        [SetUp]
        public void SetUp()
        {
            ground = new GameObject("ground");
            var collider = ground.AddComponent<BoxCollider>();
            collider.size = new Vector3(10f, 0.1f, 10f);
            ground.transform.position = new Vector3(0f, -0.05f, 0f);
            robot = InvertedPendulumBuilder.Build();
        }

        [TearDown]
        public void TearDown()
        {
            if (robot != null) Object.Destroy(robot.gameObject);
            if (ground != null) Object.Destroy(ground);
        }

        static IEnumerator StepSeconds(float seconds)
        {
            float end = Time.time + seconds;
            while (Time.time < end) yield return new WaitForFixedUpdate();
        }

        [UnityTest]
        public IEnumerator WheelsStayGroundedThenBodyFallsWithoutControl()
        {
            // (a) 最初の 0.3 秒は車輪中心の高さが半径 (0.035) 付近に留まること
            yield return StepSeconds(0.3f);
            float wheelY = robot.leftWheelBody.transform.position.y;
            Assert.That(wheelY, Is.InRange(0.030f, 0.040f), "車輪が沈む・浮く: wheelY=" + wheelY);

            // (b)(c) 2 秒後には制御なしで倒れていること、数値が発散していないこと
            yield return StepSeconds(2.0f);
            Vector3 pos = robot.baseBody.transform.position;
            Assert.IsFalse(float.IsNaN(pos.x) || float.IsNaN(pos.y) || float.IsNaN(pos.z), "位置が NaN です");
            float tiltDeg = Vector3.Angle(Vector3.up, robot.baseBody.transform.up);
            Assert.That(tiltDeg, Is.GreaterThan(30f), "制御なしでも倒れていません: tilt=" + tiltDeg);
        }

        [UnityTest]
        public IEnumerator WheelsSpinWhenDriveTargetVelocityIsSet()
        {
            // 台車が倒れる前に、両輪へ速度指令 (deg/s) を与えて回転を見る
            var driveL = robot.leftWheelBody.xDrive;
            driveL.targetVelocity = 180f;
            robot.leftWheelBody.xDrive = driveL;
            var driveR = robot.rightWheelBody.xDrive;
            driveR.targetVelocity = 180f;
            robot.rightWheelBody.xDrive = driveR;

            // 倒れ始める前 (0.2 秒) に測る。jointVelocity は rad/s で返る
            yield return StepSeconds(0.2f);
            float velL = robot.leftWheelBody.jointVelocity[0];
            float velR = robot.rightWheelBody.jointVelocity[0];
            Assert.That(velL, Is.GreaterThan(1.0f), "左車輪が指令の向きに回っていません: " + velL);
            Assert.That(velR, Is.GreaterThan(1.0f), "右車輪が指令の向きに回っていません: " + velR);
        }
    }
}
