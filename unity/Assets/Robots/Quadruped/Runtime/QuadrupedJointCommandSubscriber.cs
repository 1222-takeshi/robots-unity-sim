// /joint_commands (sensor_msgs/JointState) を受けて ArticulationDrive の目標を入れる。
// 歩容ノード（quadruped_gait）が /cmd_vel から作った関節指令を受ける側で、SO-101 と同じ契約
// （名前で関節を指し、位置 [rad] を出す）を使う。
// - name が空、position の長さが name と違う、関節名が重複している、のどれかならメッセージごと捨てる
// - 知らない名前・NaN/Inf はその要素だけ捨てる。範囲外は丸めて Clamped にする
// - 関節ごとの保留（pending）に積み、次の FixedUpdate で反映する（一部の関節だけの指令も受ける）
// - 指令が途切れたら timeoutBehavior で決めた目標に落とす。ただし脚式の安全状態の内容は設計上の判断事項の
//   ため決めておらず、既定は Hold（その場の位置を保持）。判断が出たらこの差し替え口で置き換える
// Connector のコールバックはメインスレッド（ROSConnection の Update）で呼ばれる。
using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

namespace Robots.Quadruped
{
    public class QuadrupedJointCommandSubscriber : MonoBehaviour
    {
        [Tooltip("ROS 側のトピック名（名前空間は topicNamespace で前に付ける）")] public string commandsTopic = "/joint_commands";
        [Tooltip("トピック名の前に付ける名前空間（空なら付けない）。bringup の robot ごとの分離用")] public string topicNamespace = "";
        [Tooltip("指令がこの秒数来なければ timeoutBehavior で決めた目標にする（0 以下で無効）。判断事項のため安全状態の内容は決めていない")] public float cmdTimeout = 0.5f;
        [Tooltip("指令が途切れたときの動作（脚式の安全状態の内容は判断事項。判断が出るまでの置き場で、内容は決めていない）")]
        public QuadrupedTimeoutBehavior timeoutBehavior = QuadrupedTimeoutBehavior.Hold;
        [Tooltip("同じ警告を出す最短の間隔 [s]")] public float warnInterval = 1f;

        QuadrupedRobot robot;
        ROSConnection ros;
        string resolvedTopic;
        readonly List<QuadrupedJointTarget> parsed = new List<QuadrupedJointTarget>();
        readonly float[] pending = new float[QuadrupedJointMath.JointCount];
        readonly bool[] hasPending = new bool[QuadrupedJointMath.JointCount];
        readonly Dictionary<string, float> lastWarn = new Dictionary<string, float>();
        float lastCmdTime = -1f;
        bool timedOut;

        // テスト・診断用のカウンタ（読み取り専用）
        public int ReceivedCount { get; private set; }
        public int DroppedCount { get; private set; }
        public int IgnoredElementCount { get; private set; }
        public int ClampedCount { get; private set; }

        void Start()
        {
            robot = GetComponentInParent<QuadrupedRobot>();
            if (robot == null)
            {
                Debug.LogError("[Quadruped] QuadrupedRobot が見つかりません。購読を始めません。");
                enabled = false;
                return;
            }
            ros = ROSConnection.GetOrCreateInstance();
            resolvedTopic = QuadrupedJointMath.ResolveTopic(topicNamespace, commandsTopic);
            ros.Subscribe<JointStateMsg>(resolvedTopic, OnCommand);
            Debug.Log($"[Quadruped] {resolvedTopic} を購読します");
        }

        void OnDestroy()
        {
            // Start で取ったインスタンスだけを使う（終了処理の途中で新しい ROSConnection を作らない）。
            // Unsubscribe はトピックの購読者をすべて外すので、同じトピックを別の部品が使うときは注意。
            if (ros != null && resolvedTopic != null) ros.Unsubscribe(resolvedTopic);
        }

        void OnCommand(JointStateMsg msg)
        {
            if (robot == null || robot.Map == null) { DroppedCount++; return; }
            ReceivedCount++;
            var cfg = robot.Config;
            var map = robot.Map;
            int n = QuadrupedJointMath.JointCount;
            var signs = new int[n];
            var lo = new float[n];
            var hi = new float[n];
            for (int i = 0; i < n; i++)
            {
                signs[i] = map.Sign(i, cfg);
                QuadrupedJointMath.DriveLimitsDeg(i, signs[i], out lo[i], out hi[i]);
            }
            var status = QuadrupedJointMath.ParseCommand(msg.name, msg.position, signs, lo, hi, parsed);
            if (status != QuadrupedCommandStatus.Ok)
            {
                DroppedCount++;
                WarnLimited("drop:" + status, $"[Quadruped] 指令を捨てました: {status}（name {msg.name?.Length ?? 0} 件 / position {msg.position?.Length ?? 0} 件）");
                return;
            }
            foreach (var t in parsed)
            {
                switch (t.status)
                {
                    case QuadrupedTargetStatus.UnknownJoint:
                        IgnoredElementCount++;
                        WarnLimited("unknown:" + t.name, $"[Quadruped] 知らない関節名を無視します: '{t.name}'");
                        continue;
                    case QuadrupedTargetStatus.NotFinite:
                        IgnoredElementCount++;
                        WarnLimited("nonfinite:" + t.name, $"[Quadruped] {t.name}: NaN/Inf の目標を無視します");
                        continue;
                    case QuadrupedTargetStatus.Clamped:
                        ClampedCount++;
                        WarnLimited("clamp:" + t.name, $"[Quadruped] {t.name}: 目標 {t.requestedRad:F4} rad が範囲外なので {t.targetDeg:F2} deg に丸めました");
                        break;
                }
                pending[t.index] = t.targetDeg;
                hasPending[t.index] = true;
            }
            if (!QuadrupedJointMath.HasUsableTarget(parsed)) return;
            lastCmdTime = Time.unscaledTime;
            if (timedOut) { timedOut = false; Debug.Log($"[Quadruped] {resolvedTopic}: 指令が再開しました"); }
        }

        void FixedUpdate()
        {
            if (robot == null || robot.Map == null) return;
            var bodies = robot.Map.bodies;
            for (int i = 0; i < bodies.Length; i++)
            {
                if (!hasPending[i] || bodies[i] == null) continue;
                var d = bodies[i].xDrive;
                d.target = pending[i];
                bodies[i].xDrive = d;
                hasPending[i] = false;
            }
            // 途切れの判定は実時間で行う（指令を送る側は実時間で回っているため）。
            if (!timedOut && QuadrupedJointMath.IsTimedOut(Time.unscaledTime, lastCmdTime, cmdTimeout))
            {
                timedOut = true;
                Debug.LogWarning($"[Quadruped] {resolvedTopic}: {cmdTimeout:F2} s 指令がありません（{timeoutBehavior}）");
                for (int i = 0; i < bodies.Length; i++)
                {
                    if (bodies[i] == null) continue;
                    var d = bodies[i].xDrive;
                    double cur = bodies[i].jointPosition.dofCount < 1 ? double.NaN : bodies[i].jointPosition[0];
                    d.target = QuadrupedJointMath.TimeoutTargetDeg(timeoutBehavior, d.target, cur);
                    bodies[i].xDrive = d;
                }
            }
        }

        // 同じ警告を warnInterval 秒に 1 回までに抑える。
        void WarnLimited(string key, string message)
        {
            float now = Time.unscaledTime;
            if (lastWarn.TryGetValue(key, out float last) && now - last < warnInterval) return;
            lastWarn[key] = now;
            Debug.LogWarning(message);
        }
    }
}
