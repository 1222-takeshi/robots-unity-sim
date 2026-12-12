// AC-F1-3: 往復遅延（Unity -> ROS -> Unity）。/f1/rtt_ping（std_msgs/msg/Header）を 100Hz で publish し続け、
// ROS 側の `ros2 run topic_tools relay /f1/rtt_ping /f1/rtt_pong` が返した /f1/rtt_pong を受けて RTT を測る。
// - frame_id に連番を入れ、送信時刻（Unity の実時間）は Unity 側の辞書で持つ。stamp には壁時計（UTC）を入れる
// - 最初の pong を受けてから measureSeconds（既定 60 秒）集計したら "[F1] rtt_result ..." を1行出し、次の区間へ
// - 10 秒ごとに "[F1] rtt_window ..." を出す
// 注意（未検証）: 受信は ROSConnection.Update（メインスレッド）で処理されるため、RTT には最大 1 フレーム分の待ちが乗る。
//   そのため計測中は vSync を切り targetFrameRate を上げ、平均 FPS も一緒に記録する。
//   上流 Connector は TCP_NODELAY を設定していないので Nagle で最大 40ms 遅れる可能性がある（ros_tcp_unity6_compat.md 2章）。
using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Robots.F1
{
    public class F1RttProbe : MonoBehaviour
    {
        public string pingTopic = "/f1/rtt_ping";
        public string pongTopic = "/f1/rtt_pong";
        public float rateHz = 100f;
        public float measureSeconds = 60f;
        public int targetFrameRateWhileRunning = 1000;

        ROSConnection m_Ros;
        readonly Dictionary<uint, double> m_Sent = new Dictionary<uint, double>();
        readonly List<double> m_Rtt = new List<double>();
        readonly List<double> m_WindowRtt = new List<double>();
        uint m_Seq;
        double m_NextSend;
        double m_MeasureStart = -1;
        double m_NextWindowLog;
        uint m_FirstSeqInMeasure;
        int m_Frames;
        int m_Round;

        void Start()
        {
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<HeaderMsg>(pingTopic);
            m_Ros.Subscribe<HeaderMsg>(pongTopic, OnPong);
            QualitySettings.vSyncCount = 0;
            Application.targetFrameRate = targetFrameRateWhileRunning;
            F1Config.ControlReceived += cmd => { if (cmd == "rtt_reset") ResetMeasure("control"); };
            m_NextSend = Time.realtimeSinceStartupAsDouble + 1.0;
        }

        void Update()
        {
            double now = Time.realtimeSinceStartupAsDouble;
            m_Frames++;
            // 1フレームに最大2件まで（FPS が 100 を下回っても平均レートを保つ。追いつけない分は捨てる）
            for (int k = 0; k < 2 && now >= m_NextSend; k++)
            {
                m_Seq++;
                m_Sent[m_Seq] = now;
                m_Ros.Publish(pingTopic, F1Time.Header(F1Time.WallNow(), m_Seq.ToString()));
                m_NextSend += 1.0 / rateHz;
            }
            if (now - m_NextSend > 0.1) m_NextSend = now; // 大きく遅れたら追いつこうとしない
            if (m_Sent.Count > 20000) m_Sent.Clear();    // pong が返ってこない間に溜まり続けないように

            if (m_MeasureStart >= 0 && now >= m_NextWindowLog)
            {
                m_NextWindowLog = now + 10.0;
                if (m_WindowRtt.Count > 0)
                    F1Config.Log($"rtt_window distro={Distro} n={m_WindowRtt.Count} p50_ms={Pct(m_WindowRtt, 0.5):F2} p95_ms={Pct(m_WindowRtt, 0.95):F2} max_ms={Pct(m_WindowRtt, 1.0):F2}");
                m_WindowRtt.Clear();
            }
            if (m_MeasureStart >= 0 && now - m_MeasureStart >= measureSeconds)
                Report(now);
        }

        void OnPong(HeaderMsg msg)
        {
            double now = Time.realtimeSinceStartupAsDouble;
            if (!uint.TryParse(msg.frame_id, out uint seq)) return;
            if (!m_Sent.TryGetValue(seq, out double sentAt)) return;
            m_Sent.Remove(seq);
            if (m_MeasureStart < 0)
            {
                m_MeasureStart = now;
                m_NextWindowLog = now + 10.0;
                m_FirstSeqInMeasure = seq;
                m_Frames = 0;
                F1Config.Log($"rtt_start distro={Distro} round={m_Round + 1} first_seq={seq}");
            }
            double ms = (now - sentAt) * 1000.0;
            m_Rtt.Add(ms);
            m_WindowRtt.Add(ms);
        }

        void Report(double now)
        {
            m_Round++;
            double dur = now - m_MeasureStart;
            long expected = (long)(m_Seq - m_FirstSeqInMeasure + 1);
            double loss = expected > 0 ? 100.0 * (1.0 - (double)m_Rtt.Count / expected) : double.NaN;
            int over40 = 0; foreach (var v in m_Rtt) if (v >= 40.0) over40++;
            double over40Pct = m_Rtt.Count > 0 ? 100.0 * over40 / m_Rtt.Count : double.NaN;
            string line = $"rtt_result distro={Distro} round={m_Round} duration_s={dur:F1} sent={expected} recv={m_Rtt.Count} " +
                          $"loss_pct={loss:F2} p50_ms={Pct(m_Rtt, 0.5):F2} p95_ms={Pct(m_Rtt, 0.95):F2} p99_ms={Pct(m_Rtt, 0.99):F2} " +
                          $"max_ms={Pct(m_Rtt, 1.0):F2} over40_pct={over40Pct:F2} fps_avg={m_Frames / dur:F0} rate_hz={rateHz:F0} connector={ROSConnection.k_Version}";
            F1Config.Log(line);
            F1Config.Instance?.AppendEval($"unity_rtt_{Distro}.log", line);
            ResetMeasure("report");
        }

        void ResetMeasure(string why)
        {
            m_Rtt.Clear();
            m_WindowRtt.Clear();
            m_MeasureStart = -1;
            if (why != "report") F1Config.Log($"rtt_reset reason={why}");
        }

        static string Distro => F1Config.Instance != null ? F1Config.Instance.Distro : "unknown";

        static double Pct(List<double> xs, double q)
        {
            if (xs.Count == 0) return double.NaN;
            var s = new List<double>(xs);
            s.Sort();
            int i = (int)System.Math.Round(q * (s.Count - 1));
            return s[System.Math.Clamp(i, 0, s.Count - 1)];
        }
    }
}
