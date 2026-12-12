// DiffDrive の真値（車体の実際の姿勢）を ROS 座標へ変換する純粋関数群。
// 座標の対応は LiDAR と同じ約束を使う：ROS の +X 前方 / +Y 左は、
// Unity の +Z 前方 / -X 左に対応する。したがって Unity ワールド位置
// (ux, uz) は ROS では (uz, -ux) になり、Unity ワールドの前方ベクトル
// (fx, fz) が指す ROS の向きは atan2(-fx, fz) になる。
// map フレームの原点は部屋の中心＝開始姿勢で、Unity ワールドの原点と
// 一致する（部屋も車体も Unity 原点を中心に生成される）。
using System;

namespace Robots.DiffDrive
{
    public static class DiffDriveTruthMath
    {
        public const string DefaultTopic = "/sim/truth";
        public const string DefaultFrameId = "map";
        public const float DefaultPublishRateHz = 20.0f;

        /// <summary>Unity ワールド位置 (x, z) を ROS の平面位置 (x, y) にする。</summary>
        public static void RosPosition(double unityX, double unityZ, out double x, out double y)
        {
            x = unityZ;
            y = -unityX;
        }

        /// <summary>Unity ワールドの前方ベクトル (x, z) から ROS の yaw [rad] を得る。</summary>
        public static double RosYaw(double forwardX, double forwardZ)
        {
            return Math.Atan2(-forwardX, forwardZ);
        }

        /// <summary>yaw [rad] を ROS のクォータニオン (x, y, z, w) にする。</summary>
        public static void RosQuaternion(
            double yaw, out double qx, out double qy, out double qz, out double qw)
        {
            qx = 0.0;
            qy = 0.0;
            qz = Math.Sin(yaw * 0.5);
            qw = Math.Cos(yaw * 0.5);
        }

        public static bool IsValidConfiguration(string topic, string frameId, float publishRateHz)
        {
            return !string.IsNullOrEmpty(topic)
                   && !string.IsNullOrEmpty(frameId)
                   && !float.IsNaN(publishRateHz) && !float.IsInfinity(publishRateHz)
                   && publishRateHz > 0.0f;
        }
    }
}
