// ROS2/ROS1 の define の違いを吸収する小さなヘルパー（TimeMsg と HeaderMsg のコンストラクタが define で変わるため。
// Connector v0.7.0 の HandwrittenMessages/msg/TimeMsg.cs と HeaderMsg.cs で確認）
using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;

namespace Robots.F1
{
    public static class F1Time
    {
        public static TimeMsg FromSeconds(double seconds)
        {
            long ns = (long)Math.Round(seconds * 1e9);
            long sec = ns / 1000000000L;
            uint nsec = (uint)(ns - sec * 1000000000L);
#if ROS2
            return new TimeMsg((int)sec, nsec);
#else
            return new TimeMsg((uint)sec, nsec);
#endif
        }

        public static TimeMsg WallNow()
        {
            return FromSeconds((DateTime.UtcNow - DateTime.UnixEpoch).TotalSeconds);
        }

        public static HeaderMsg Header(TimeMsg stamp, string frameId)
        {
#if ROS2
            return new HeaderMsg(stamp, frameId);
#else
            return new HeaderMsg(0, stamp, frameId);
#endif
        }
    }
}
