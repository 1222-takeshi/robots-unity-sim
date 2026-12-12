// F3a /sim/reset（トピック方式）。docs/sim_common/sim_reset.md が仕様。
//   購読 /sim/reset_request (std_msgs/Header): frame_id = 10 進の seq、stamp = 呼ぶ側の時刻（参考）
//   発行 /sim/reset_done    (std_msgs/Header): frame_id = 同じ seq、stamp = リセット後の最初の物理ステップの sim 時刻
// seq の冪等は SimResetCore（完了済みの再送は stamp を覚えておいて応答だけ出し直す）。
// 使っている Connector API（v0.7.0）: ROSConnection.GetOrCreateInstance(), RegisterPublisher<T>(topic, queueSize, latch), Subscribe<T>(topic, Action<T>), Publish(topic, msg)
using System;
using System.Collections;
using System.Collections.Generic;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.SimCommon
{
    public class SimResetService : MonoBehaviour
    {
        public const string DefaultRequestTopic = "/sim/reset_request";
        public const string DefaultDoneTopic = "/sim/reset_done";

        [Tooltip("要求を受けるトピック（std_msgs/Header）")] public string requestTopic = DefaultRequestTopic;
        [Tooltip("応答を出すトピック（std_msgs/Header）")] public string doneTopic = DefaultDoneTopic;
        [Tooltip("応答の publish キュー（Endpoint 側の QoS depth。1 以上）")] [Min(1)] public int doneQueueSize = 10;

        static readonly List<SimResetTarget> s_Targets = new List<SimResetTarget>();

        public static void Register(SimResetTarget t) { if (!s_Targets.Contains(t)) s_Targets.Add(t); }
        public static void Unregister(SimResetTarget t) { s_Targets.Remove(t); }

        /// <summary>実行を始めた要求の数（再送・完了済みの再応答は数えない）。</summary>
        public int ExecutedCount { get; private set; }
        /// <summary>応答を出した回数（再応答を含む）。</summary>
        public int DoneSentCount { get; private set; }
        public int ReplayCount { get; private set; }
        public int IgnoredCount { get; private set; }
        public int RejectedCount { get; private set; }

        readonly SimResetCore m_Core = new SimResetCore();
        readonly Queue<uint> m_Pending = new Queue<uint>();
        ROSConnection m_Ros;
        bool m_Running;

        void Start()
        {
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<HeaderMsg>(doneTopic, Mathf.Max(1, doneQueueSize));
            m_Ros.Subscribe<HeaderMsg>(requestTopic, OnRequest);
            Debug.Log($"[SimReset] ready request={requestTopic} done={doneTopic}");
        }

        void OnRequest(HeaderMsg msg)
        {
            if (!SimResetCore.TryParseSeq(msg.frame_id, out uint seq))
            {
                RejectedCount++;
                Debug.LogWarning($"[SimReset] rejected request frame_id='{msg.frame_id}' (seq must be a decimal uint32)");
                return;
            }
            switch (m_Core.Decide(seq, out double stamp))
            {
                case SimResetDecision.Execute:
                    Debug.Log($"[SimReset] request seq={seq} -> execute");
                    m_Pending.Enqueue(seq);
                    if (!m_Running) StartCoroutine(RunPending());
                    break;
                case SimResetDecision.Replay:
                    ReplayCount++;
                    Debug.Log($"[SimReset] request seq={seq} -> replay done stamp={stamp:F6}");
                    PublishDone(seq, stamp);
                    break;
                default:
                    IgnoredCount++;
                    Debug.Log($"[SimReset] request seq={seq} -> in progress, ignored");
                    break;
            }
        }

        IEnumerator RunPending()
        {
            m_Running = true;
            while (m_Pending.Count > 0)
            {
                uint seq = m_Pending.Dequeue();
                ExecutedCount++;
                Debug.Log($"[SimReset] reset start seq={seq} targets={s_Targets.Count}");
                bool ok = true;
                foreach (SimResetTarget t in s_Targets.ToArray())
                {
                    if (t == null) continue;
                    IEnumerator it = t.OnReset();
                    while (true)
                    {
                        bool more;
                        try { more = it.MoveNext(); }
                        catch (Exception e) { Debug.LogError($"[SimReset] target {t.name} failed seq={seq}: {e}"); ok = false; more = false; }
                        if (!more) break;
                        yield return it.Current;
                    }
                    if (!ok) break;
                }
                if (!ok) { m_Core.Abort(seq); continue; }
                // 以降の物理ステップは必ずリセット後。その最初のステップの時刻を stamp にする（これより前の stamp は呼ぶ側が捨てる）
                yield return new WaitForFixedUpdate();
                double stamp = Time.fixedTimeAsDouble + Time.fixedDeltaTime;
                m_Core.Complete(seq, stamp);
                Debug.Log($"[SimReset] reset done seq={seq} stamp={stamp:F6}");
                PublishDone(seq, stamp);
            }
            m_Running = false;
        }

        void PublishDone(uint seq, double stamp)
        {
            DoneSentCount++;
            ToRosTime(stamp, out int sec, out uint nsec);
            // Connector は送信スレッドで後からシリアライズするので、毎回新しいメッセージを作る
            m_Ros.Publish(doneTopic, new HeaderMsg { stamp = new TimeMsg(sec, nsec), frame_id = seq.ToString(System.Globalization.CultureInfo.InvariantCulture) });
        }

        /// <summary>時刻 [s] を builtin_interfaces/Time の (sec, nanosec) にする。負の値は 0。</summary>
        public static void ToRosTime(double seconds, out int sec, out uint nanosec)
        {
            if (!(seconds > 0)) { sec = 0; nanosec = 0; return; }
            double whole = Math.Floor(seconds);
            long ns = (long)Math.Round((seconds - whole) * 1e9);
            if (ns >= 1000000000L) { whole += 1; ns -= 1000000000L; }
            sec = (int)whole;
            nanosec = (uint)ns;
        }
    }
}
