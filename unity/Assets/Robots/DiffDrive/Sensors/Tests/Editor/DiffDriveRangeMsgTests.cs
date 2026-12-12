// DiffDriveRangeMsg の EditMode テスト。現行 ROS 2（Jazzy）の sensor_msgs/Range と
// シリアライズが一致すること（末尾の variance を含み、同梱生成クラスより 4 バイト長い）を担保する。
using System;
using System.IO;
using NUnit.Framework;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;

namespace Robots.DiffDrive.Tests
{
    public class DiffDriveRangeMsgTests
    {
        static HeaderMsg SampleHeader()
        {
            return new HeaderMsg
            {
                stamp = DiffDriveTimeMath.CreateTimeMsg(12.5),
                frame_id = DiffDriveSonarMath.DefaultFrameId,
            };
        }

        static byte[] Serialize(Message message)
        {
            var serializer = new MessageSerializer();
            serializer.SerializeMessage(message);
            using (var stream = new MemoryStream())
            {
                serializer.SendTo(stream);
                return stream.ToArray();
            }
        }

        [Test]
        public void RosMessageName_IsSensorMsgsRange()
        {
            Assert.AreEqual("sensor_msgs/Range", DiffDriveRangeMsg.k_RosMessageName);
            Assert.AreEqual("sensor_msgs/Range", new DiffDriveRangeMsg().RosMessageName);
        }

        [Test]
        public void Serialize_IsFourBytesLongerThanBundledRangeMsg()
        {
            var msg = new DiffDriveRangeMsg(
                SampleHeader(), DiffDriveRangeMsg.ULTRASOUND, 0.26f, 0.02f, 4.0f, 1.25f, 0.0001f);
            var bundled = new RangeMsg(
                SampleHeader(), RangeMsg.ULTRASOUND, 0.26f, 0.02f, 4.0f, 1.25f);

            byte[] bytes = Serialize(msg);
            byte[] bundledBytes = Serialize(bundled);

            // Jazzy の Range は末尾の float32 variance の分だけ長い。
            Assert.AreEqual(bundledBytes.Length + sizeof(float), bytes.Length);
        }

        [Test]
        public void Serialize_PutsVarianceAtTheTail()
        {
            const float variance = 0.0004f;
            var msg = new DiffDriveRangeMsg(
                SampleHeader(), DiffDriveRangeMsg.ULTRASOUND, 0.26f, 0.02f, 4.0f, 1.25f, variance);

            byte[] bytes = Serialize(msg);

            float tail = BitConverter.ToSingle(bytes, bytes.Length - sizeof(float));
            Assert.AreEqual(variance, tail, 1e-9f);
        }

        [Test]
        public void SerializeDeserialize_RoundTripsAllFields()
        {
            var msg = new DiffDriveRangeMsg(
                SampleHeader(), DiffDriveRangeMsg.ULTRASOUND, 0.26f, 0.02f, 4.0f, 1.25f, 0.0001f);
            byte[] bytes = Serialize(msg);

            var deserializer = new MessageDeserializer();
            deserializer.InitWithBuffer(bytes);
            DiffDriveRangeMsg result = DiffDriveRangeMsg.Deserialize(deserializer);

            Assert.AreEqual(msg.header.stamp.sec, result.header.stamp.sec);
            Assert.AreEqual(msg.header.stamp.nanosec, result.header.stamp.nanosec);
            Assert.AreEqual(msg.header.frame_id, result.header.frame_id);
            Assert.AreEqual(msg.radiation_type, result.radiation_type);
            Assert.AreEqual(msg.field_of_view, result.field_of_view);
            Assert.AreEqual(msg.min_range, result.min_range);
            Assert.AreEqual(msg.max_range, result.max_range);
            Assert.AreEqual(msg.range, result.range);
            Assert.AreEqual(msg.variance, result.variance);
        }
    }
}
