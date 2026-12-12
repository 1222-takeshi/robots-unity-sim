// DiffDriveSonarPublisher の EditMode テスト。既定値と Range メッセージの組み立てを確認する。
// 測距と送信そのものは PlayMode / 実接続で確認する範囲なので、ここでは触らない。
using NUnit.Framework;
using RosMessageTypes.Std;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveSonarPublisherTests
    {
        GameObject m_Go;
        DiffDriveSonarPublisher m_Publisher;

        [SetUp]
        public void SetUp()
        {
            m_Go = new GameObject("sonar-publisher-test");
            m_Publisher = m_Go.AddComponent<DiffDriveSonarPublisher>();
        }

        [TearDown]
        public void TearDown()
        {
            Object.DestroyImmediate(m_Go);
        }

        [Test]
        public void Defaults_MatchSonarMath()
        {
            Assert.AreEqual(DiffDriveSonarMath.DefaultTopic, m_Publisher.topic);
            Assert.AreEqual(DiffDriveSonarMath.DefaultFrameId, m_Publisher.frameId);
            Assert.AreEqual(DiffDriveSonarMath.DefaultRangeMin, m_Publisher.rangeMin);
            Assert.AreEqual(DiffDriveSonarMath.DefaultRangeMax, m_Publisher.rangeMax);
            Assert.AreEqual(DiffDriveSonarMath.DefaultFieldOfViewRad, m_Publisher.fieldOfViewRad);
            Assert.AreEqual(DiffDriveSonarMath.DefaultRayCount, m_Publisher.rayCount);
            Assert.AreEqual(DiffDriveSonarMath.DefaultRangeVariance, m_Publisher.rangeVariance);
            Assert.AreEqual(float.PositiveInfinity, m_Publisher.LastRange);
        }

        [Test]
        public void CreateRangeMessage_CarriesConfigurationAndValue()
        {
            var header = new HeaderMsg { frame_id = "sonar_front_link" };
            DiffDriveRangeMsg msg = m_Publisher.CreateRangeMessage(header, 1.25f);

            Assert.AreSame(header, msg.header);
            Assert.AreEqual(DiffDriveRangeMsg.ULTRASOUND, msg.radiation_type);
            Assert.AreEqual(m_Publisher.fieldOfViewRad, msg.field_of_view);
            Assert.AreEqual(m_Publisher.rangeMin, msg.min_range);
            Assert.AreEqual(m_Publisher.rangeMax, msg.max_range);
            Assert.AreEqual(1.25f, msg.range);
            Assert.AreEqual(m_Publisher.rangeVariance, msg.variance);
        }

        [Test]
        public void CreateRangeMessage_NoReturnIsInfinity()
        {
            DiffDriveRangeMsg msg = m_Publisher.CreateRangeMessage(new HeaderMsg(), DiffDriveSonarMath.NoReturn);
            Assert.AreEqual(float.PositiveInfinity, msg.range);
        }
    }
}
