// DiffDriveLidarPublisher のスキャン可視化（デバッグレイ描画）切り替えの EditMode テスト。
// 描画の有効・無効だけを確認し、/scan の測定・送信には触らない。
using NUnit.Framework;
using RosMessageTypes.Std;
using UnityEngine;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveLidarPublisherTests
    {
        GameObject m_Go;
        DiffDriveLidarPublisher m_Publisher;

        [SetUp]
        public void SetUp()
        {
            m_Go = new GameObject("lidar-publisher-test");
            m_Publisher = m_Go.AddComponent<DiffDriveLidarPublisher>();
        }

        [TearDown]
        public void TearDown()
        {
            Object.DestroyImmediate(m_Go);
        }

        [Test]
        public void VisualizationTopicDefault_IsSimScanViz()
        {
            Assert.AreEqual("/sim/scan_viz", DiffDriveLidarMath.DefaultVisualizationTopic);
            Assert.AreEqual(DiffDriveLidarMath.DefaultVisualizationTopic, m_Publisher.visualizationTopic);
        }

        [Test]
        public void Visualization_DefaultIsOff()
        {
            Assert.IsFalse(m_Publisher.drawDebugRays);
            Assert.IsFalse(m_Publisher.ScanVisualizationEnabled);
        }

        [Test]
        public void SetScanVisualization_TogglesState()
        {
            m_Publisher.SetScanVisualization(true);
            Assert.IsTrue(m_Publisher.ScanVisualizationEnabled);
            Assert.IsTrue(m_Publisher.drawDebugRays);

            // 同じ値を繰り返しても状態はそのまま（状態の設定なので冪等）。
            m_Publisher.SetScanVisualization(true);
            Assert.IsTrue(m_Publisher.ScanVisualizationEnabled);

            m_Publisher.SetScanVisualization(false);
            Assert.IsFalse(m_Publisher.ScanVisualizationEnabled);
            Assert.IsFalse(m_Publisher.drawDebugRays);
        }

        [Test]
        public void BoolMessage_TogglesState()
        {
            m_Publisher.OnScanVisualizationMessage(new BoolMsg(true));
            Assert.IsTrue(m_Publisher.ScanVisualizationEnabled);

            m_Publisher.OnScanVisualizationMessage(new BoolMsg(false));
            Assert.IsFalse(m_Publisher.ScanVisualizationEnabled);
        }
    }
}
