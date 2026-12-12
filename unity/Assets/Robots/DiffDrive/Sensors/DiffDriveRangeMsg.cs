// sensor_msgs/Range のプロジェクト内定義（現行 ROS 2 の定義に一致させたもの）。
// ROS-TCP-Connector v0.7.0 同梱の生成クラス（RosMessageTypes.Sensor.RangeMsg）は
// 現行 ROS 2（Jazzy）の Range.msg にある末尾の float32 variance を持たず、
// シリアライズが 4 バイト短くなる。そのため購読側（Fast CDR）がデシリアライズに
// 失敗し、Range を通常購読で受信できない。
// フィールドの並びは Jazzy の sensor_msgs/msg/Range の定義順そのままにする。
// 登録名は同梱クラスと同じ "sensor_msgs/Range" になる。MessageRegistry は
// 名前に対するデシリアライズ関数の登録を上書きする（警告のみ）で、送信側は
// 型ごとの登録で名前を引くため、このクラスを使う送信には影響しない。
using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector.MessageGeneration;

namespace Robots.DiffDrive
{
    [Serializable]
    public class DiffDriveRangeMsg : Message
    {
        public const string k_RosMessageName = "sensor_msgs/Range";
        public override string RosMessageName => k_RosMessageName;

        // Radiation type enums（sensor_msgs/Range の定義）
        public const byte ULTRASOUND = 0;
        public const byte INFRARED = 1;

        public HeaderMsg header;
        public byte radiation_type;
        public float field_of_view;
        public float min_range;
        public float max_range;
        public float range;

        // 現行 ROS 2 の Range にのみある末尾フィールド [m^2]。
        // 0 は「分散不明」と解釈される（Range.msg の定義）。
        public float variance;

        public DiffDriveRangeMsg()
        {
            header = new HeaderMsg();
            radiation_type = 0;
            field_of_view = 0.0f;
            min_range = 0.0f;
            max_range = 0.0f;
            range = 0.0f;
            variance = 0.0f;
        }

        public DiffDriveRangeMsg(HeaderMsg header, byte radiation_type, float field_of_view,
            float min_range, float max_range, float range, float variance)
        {
            this.header = header;
            this.radiation_type = radiation_type;
            this.field_of_view = field_of_view;
            this.min_range = min_range;
            this.max_range = max_range;
            this.range = range;
            this.variance = variance;
        }

        public static DiffDriveRangeMsg Deserialize(MessageDeserializer deserializer) => new DiffDriveRangeMsg(deserializer);

        private DiffDriveRangeMsg(MessageDeserializer deserializer)
        {
            header = HeaderMsg.Deserialize(deserializer);
            deserializer.Read(out radiation_type);
            deserializer.Read(out field_of_view);
            deserializer.Read(out min_range);
            deserializer.Read(out max_range);
            deserializer.Read(out range);
            deserializer.Read(out variance);
        }

        public override void SerializeTo(MessageSerializer serializer)
        {
            serializer.Write(header);
            serializer.Write(radiation_type);
            serializer.Write(field_of_view);
            serializer.Write(min_range);
            serializer.Write(max_range);
            serializer.Write(range);
            serializer.Write(variance);
        }

        public override string ToString()
        {
            return "DiffDriveRangeMsg (sensor_msgs/Range): " +
                   "\nheader: " + header.ToString() +
                   "\nradiation_type: " + radiation_type.ToString() +
                   "\nfield_of_view: " + field_of_view.ToString() +
                   "\nmin_range: " + min_range.ToString() +
                   "\nmax_range: " + max_range.ToString() +
                   "\nrange: " + range.ToString() +
                   "\nvariance: " + variance.ToString();
        }

#if UNITY_EDITOR
        [UnityEditor.InitializeOnLoadMethod]
#else
        [UnityEngine.RuntimeInitializeOnLoadMethod]
#endif
        public static void Register()
        {
            MessageRegistry.Register(k_RosMessageName, Deserialize);
        }
    }
}
