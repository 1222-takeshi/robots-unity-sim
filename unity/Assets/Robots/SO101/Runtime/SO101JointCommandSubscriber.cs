// /joint_commands（sensor_msgs/msg/JointState）を受けて、名前で対応する関節の xDrive.target を設定する。
// - name と position は必須。velocity と effort は使わない。並び順は問わず、一部の関節だけの指令も受ける。
// - name が空、position の長さが name と違う、関節名が重複している、のどれかならメッセージごと捨てる。
// - 知らない名前と NaN/Inf はその要素だけ捨てる。範囲外の目標は URDF の可動範囲（sign を反映した度）に丸めて警告する。
// - 受け取った最新の指令を次の FixedUpdate で反映する。cmdTimeout を過ぎたら timeoutBehavior に従う（コンポーネントの既定は Hold）。
//   途切れの判定の時刻は、目標として使える要素が 1 つ以上あった指令でだけ更新する。
// Connector のコールバックはメインスレッド（ROSConnection の Update）で呼ばれる。
using System.Collections.Generic;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.SO101
{
    [RequireComponent(typeof(SO101Arm))]
    public class SO101JointCommandSubscriber : MonoBehaviour
    {
        [Tooltip("購読するトピック。ros2_control に移るときは /robot_joint_commands")] public string topic = "/joint_commands";
        [Tooltip("名前空間の接頭辞（例 /arm）。空なら付けない")] public string topicNamespace = "";
        [Tooltip("指令が途切れたとみなす時間 [s]。0 で無効")] public float cmdTimeout = 0.5f;
        [Tooltip("Hold: 途切れた時点の位置を目標にする／KeepLastTarget: 最後の目標のまま")] public SO101TimeoutBehavior timeoutBehavior = SO101TimeoutPolicy.ComponentDefault;
        [Tooltip("true にすると、Setup メニューが timeoutBehavior を書き換えない（Hold を意図して選んだときに付ける）")] public bool timeoutBehaviorExplicit = false;
        [Tooltip("同じ関節・同じ種類の警告を出す最短の間隔 [s]")] public float warnInterval = 1f;

        public string ResolvedTopic { get; private set; }
        public int ReceivedCount { get; private set; }
        public int DroppedCount { get; private set; }
        public int IgnoredElementCount { get; private set; }
        public int ClampedCount { get; private set; }

        SO101Arm m_Arm;
        ROSConnection m_Ros;
        readonly List<SO101JointTarget> m_Parsed = new List<SO101JointTarget>();
        readonly float[] m_Pending = new float[SO101JointMath.JointCount];
        readonly bool[] m_HasPending = new bool[SO101JointMath.JointCount];
        readonly Dictionary<string, float> m_LastWarn = new Dictionary<string, float>();
        float m_LastCmdTime = -1f;
        bool m_TimedOut;

        void Awake() { m_Arm = GetComponent<SO101Arm>(); }

        void Start()
        {
            ResolvedTopic = SO101JointMath.ResolveTopic(topicNamespace, topic);
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.Subscribe<JointStateMsg>(ResolvedTopic, OnCommand);
            Debug.Log($"[SO101] subscribe {ResolvedTopic} (sensor_msgs/JointState), cmdTimeout={cmdTimeout:F2} s, timeoutBehavior={timeoutBehavior}{(timeoutBehaviorExplicit ? " (explicit)" : "")}");
        }

        void OnDestroy()
        {
            // Start で取ったインスタンスだけを使う（終了処理の途中で新しい ROSConnection を作らない）。
            // Unsubscribe はトピックの購読者をすべて外すので、同じトピックを別の部品が使うときは注意。
            if (m_Ros != null) m_Ros.Unsubscribe(ResolvedTopic);
        }

        /// <summary>key ごとに warnInterval 秒に 1 回だけ警告を出す。</summary>
        void WarnLimited(string key, string message)
        {
            float now = Time.unscaledTime;
            if (m_LastWarn.TryGetValue(key, out float last) && now - last < warnInterval) return;
            m_LastWarn[key] = now;
            Debug.LogWarning(message);
        }

        void OnCommand(JointStateMsg msg)
        {
            if (!m_Arm.Ready) { DroppedCount++; return; }
            ReceivedCount++;
            var map = m_Arm.Map;
            int n = SO101JointMath.JointCount;
            var signs = new int[n];
            var lo = new float[n];
            var hi = new float[n];
            for (int i = 0; i < n; i++)
            {
                signs[i] = map.Sign(i, m_Arm.driveConfig);
                SO101JointMath.DriveLimitsDeg(i, signs[i], out lo[i], out hi[i]);
            }
            var status = SO101JointMath.ParseCommand(msg.name, msg.position, signs, lo, hi, m_Parsed);
            if (status != SO101CommandStatus.Ok)
            {
                DroppedCount++;
                WarnLimited("drop:" + status, $"[SO101] {ResolvedTopic}: メッセージを捨てました（{status}: name={msg.name?.Length ?? 0}, position={msg.position?.Length ?? 0}）");
                return;
            }
            foreach (var t in m_Parsed)
            {
                switch (t.status)
                {
                    case SO101TargetStatus.UnknownJoint:
                        IgnoredElementCount++;
                        WarnLimited("unknown:" + t.name, $"[SO101] 知らない関節名を無視します: '{t.name}'");
                        continue;
                    case SO101TargetStatus.NotFinite:
                        IgnoredElementCount++;
                        WarnLimited("nonfinite:" + t.name, $"[SO101] {t.name}: NaN/Inf の目標を無視します");
                        continue;
                    case SO101TargetStatus.Clamped:
                        ClampedCount++;
                        WarnLimited("clamp:" + t.name, $"[SO101] {t.name}: 目標 {t.requestedRad:F4} rad が範囲外なので {t.targetDeg:F2} deg に丸めました");
                        break;
                }
                m_Pending[t.index] = t.targetDeg;
                m_HasPending[t.index] = true;
            }
            if (!SO101JointMath.HasUsableTarget(m_Parsed)) return;
            m_LastCmdTime = Time.unscaledTime;
            if (m_TimedOut) { m_TimedOut = false; Debug.Log($"[SO101] {ResolvedTopic}: 指令が再開しました"); }
        }

        void FixedUpdate()
        {
            if (!m_Arm.Ready) return;
            var bodies = m_Arm.Map.bodies;
            for (int i = 0; i < bodies.Length; i++)
            {
                if (!m_HasPending[i]) continue;
                var d = bodies[i].xDrive;
                d.target = m_Pending[i];
                bodies[i].xDrive = d;
                m_HasPending[i] = false;
            }
            // 途切れの判定は実時間で行う（指令を送る側は実時間で回っているため）
            if (!m_TimedOut && SO101JointMath.IsTimedOut(Time.unscaledTime, m_LastCmdTime, cmdTimeout))
            {
                m_TimedOut = true;
                Debug.LogWarning($"[SO101] {ResolvedTopic}: {cmdTimeout:F2} s 指令がありません（{timeoutBehavior}）");
                for (int i = 0; i < bodies.Length; i++)
                {
                    var d = bodies[i].xDrive;
                    double cur = bodies[i].jointPosition.dofCount < 1 ? double.NaN : bodies[i].jointPosition[0];
                    d.target = SO101JointMath.TimeoutTargetDeg(timeoutBehavior, d.target, cur);
                    bodies[i].xDrive = d;
                }
            }
        }
    }
}
