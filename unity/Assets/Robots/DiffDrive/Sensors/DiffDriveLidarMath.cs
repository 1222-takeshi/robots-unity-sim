// DiffDrive の LaserScan の幾何と値の丸め（Unity の Raycast や ROS 送信に依存しない）。
// ROS の約束: frame は laser_frame、+X が前方、+Y が左、+Z が上。角度は +Z まわりの左回りで、0 は前方。
// Unity のセンサー原点オブジェクトの約束: +Z が前方、+Y が上、-X が左。
// したがって ROS 角度 theta の Unity ローカル方向は (-sin(theta), 0, cos(theta)) になる。
using System;

namespace Robots.DiffDrive
{
    public static class DiffDriveLidarMath
    {
        public const string DefaultTopic = "/scan";
        public const string DefaultVisualizationTopic = "/sim/scan_viz";
        public const string DefaultFrameId = "laser_frame";
        public const int DefaultBeamCount = 360;
        public const float DefaultRangeMin = 0.12f;
        public const float DefaultRangeMax = 8.0f;
        public const float DefaultPublishRateHz = 5.0f;
        public const float InvalidRange = 0.0f;

        public static float AngleMin => (float)-Math.PI;

        public static float AngleIncrement(int beamCount)
        {
            return beamCount > 0 ? (float)(2.0 * Math.PI / beamCount) : 0.0f;
        }

        /// <summary>index 番目のビームの ROS 角度 [rad]。範囲外は 0。</summary>
        public static float AngleAt(int index, int beamCount)
        {
            if (beamCount <= 0 || index < 0 || index >= beamCount)
                return 0.0f;
            return (float)(-Math.PI + index * (2.0 * Math.PI / beamCount));
        }

        /// <summary>
        /// 最後のビームの角度 [rad]。LaserScan.angle_max は最後のビームの角度なので、
        /// 360 度を重複させないよう +PI ではなく +PI - angle_increment になる。
        /// </summary>
        public static float AngleMax(int beamCount)
        {
            return beamCount > 0 ? AngleAt(beamCount - 1, beamCount) : AngleMin;
        }

        /// <summary>ROS の平面方向（+X 前方、+Y 左）。</summary>
        public static void RosDirection(float angleRad, out double x, out double y)
        {
            x = Math.Cos(angleRad);
            y = Math.Sin(angleRad);
        }

        /// <summary>Unity のセンサー原点ローカル方向（+Z 前方、+Y 上、-X 左）。</summary>
        public static void UnityLocalDirection(float angleRad, out float x, out float y, out float z)
        {
            x = (float)-Math.Sin(angleRad);
            y = 0.0f;
            z = (float)Math.Cos(angleRad);
        }

        /// <summary>
        /// Raycast の結果を LaserScan.ranges の値にする。
        /// 当たらなかった場合と、有限でない・範囲外の距離は、実機ドライバ設定
        /// invalid_range_is_inf=false の意味に合わせて 0.0 にする。
        /// </summary>
        public static float SanitizeRange(bool hit, float distance, float rangeMin, float rangeMax)
        {
            if (!hit || float.IsNaN(distance) || float.IsInfinity(distance))
                return InvalidRange;
            if (!(rangeMin >= 0.0f) || !(rangeMax > rangeMin))
                return InvalidRange;
            return distance < rangeMin || distance > rangeMax ? InvalidRange : distance;
        }

        public static bool IsValidConfiguration(int beamCount, float rangeMin, float rangeMax, float publishRateHz)
        {
            return beamCount >= 3
                   && !float.IsNaN(rangeMin) && !float.IsInfinity(rangeMin)
                   && !float.IsNaN(rangeMax) && !float.IsInfinity(rangeMax)
                   && rangeMin >= 0.0f && rangeMax > rangeMin
                   && !float.IsNaN(publishRateHz) && !float.IsInfinity(publishRateHz)
                   && publishRateHz > 0.0f;
        }
    }
}
