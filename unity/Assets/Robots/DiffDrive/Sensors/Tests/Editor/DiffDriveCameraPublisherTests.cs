// DiffDriveCameraPublisher の EditMode テスト。既定値と CameraInfo の組み立てを確認する。
// 描画と送信そのものは PlayMode / 実接続で確認する範囲なので、ここでは触らない。
using NUnit.Framework;
using RosMessageTypes.Std;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveCameraPublisherTests
    {
        GameObject m_Go;
        DiffDriveCameraPublisher m_Publisher;

        [SetUp]
        public void SetUp()
        {
            m_Go = new GameObject("camera-publisher-test");
            m_Publisher = m_Go.AddComponent<DiffDriveCameraPublisher>();
        }

        [TearDown]
        public void TearDown()
        {
            Object.DestroyImmediate(m_Go);
        }

        [Test]
        public void Defaults_MatchCameraMath()
        {
            Assert.AreEqual(DiffDriveCameraMath.DefaultImageTopic, m_Publisher.imageTopic);
            Assert.AreEqual(DiffDriveCameraMath.DefaultCameraInfoTopic, m_Publisher.cameraInfoTopic);
            Assert.AreEqual(DiffDriveCameraMath.DefaultFrameId, m_Publisher.frameId);
            Assert.AreEqual(DiffDriveCameraMath.DefaultWidth, m_Publisher.imageWidth);
            Assert.AreEqual(DiffDriveCameraMath.DefaultHeight, m_Publisher.imageHeight);
            Assert.AreEqual(DiffDriveCameraMath.DefaultHorizontalFovDeg, m_Publisher.horizontalFovDeg);
            Assert.AreEqual(0.0f, m_Publisher.noiseStdDev);
            Assert.AreEqual(1.0f, m_Publisher.brightnessGain);
        }

        [Test]
        public void CreateCameraInfoMessage_CarriesHeaderAndSize()
        {
            var header = new HeaderMsg { frame_id = "camera_frame" };
            var info = m_Publisher.CreateCameraInfoMessage(header);

            Assert.AreSame(header, info.header);
            Assert.AreEqual((uint)DiffDriveCameraMath.DefaultWidth, info.width);
            Assert.AreEqual((uint)DiffDriveCameraMath.DefaultHeight, info.height);
            Assert.AreEqual(DiffDriveCameraMath.DistortionModel, info.distortion_model);
            Assert.AreEqual(9, info.k.Length);
            Assert.AreEqual(12, info.p.Length);
            Assert.AreEqual(320.0, info.k[2], 1e-9);
            Assert.AreEqual(240.0, info.k[5], 1e-9);
        }

        [Test]
        public void CreateCameraInfoMessage_FollowsConfiguredSize()
        {
            m_Publisher.imageWidth = 320;
            m_Publisher.imageHeight = 240;
            var info = m_Publisher.CreateCameraInfoMessage(new HeaderMsg());
            Assert.AreEqual(320u, info.width);
            Assert.AreEqual(240u, info.height);
            Assert.AreEqual(160.0, info.k[2], 1e-9);
            Assert.AreEqual(120.0, info.k[5], 1e-9);
        }
    }
}
