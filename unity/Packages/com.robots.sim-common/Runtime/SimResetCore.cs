// /sim/reset の seq の冪等判定。Unity にも ROS にも依存しない（EditMode 試験でそのまま呼ぶ）。
//   新しい seq               -> Execute（リセットを実行する。完了までの間は処理中として覚える）
//   処理中の seq（再送）      -> Ignore（完了したら応答が出るので何もしない）
//   完了済みの seq（再送）    -> Replay（記録した stamp で応答だけ出し直す。リセットは再実行しない）
// 完了済みは直近 Capacity 件だけ覚える（古いものから捨てる）。捨てた seq が再送されると新しい要求として扱う。
using System.Collections.Generic;

namespace Robots.SimCommon
{
    public enum SimResetDecision { Execute, Ignore, Replay }

    public class SimResetCore
    {
        public const int DefaultCapacity = 64;

        readonly int m_Capacity;
        readonly HashSet<uint> m_InFlight = new HashSet<uint>();
        readonly Dictionary<uint, double> m_Done = new Dictionary<uint, double>();
        readonly Queue<uint> m_DoneOrder = new Queue<uint>();

        public SimResetCore(int capacity = DefaultCapacity) { m_Capacity = capacity < 1 ? 1 : capacity; }

        public int InFlightCount => m_InFlight.Count;
        public int DoneCount => m_Done.Count;

        /// <summary>要求 seq の扱いを決める。Execute を返したら、その seq は Complete か Abort を呼ぶまで処理中。</summary>
        public SimResetDecision Decide(uint seq, out double doneStamp)
        {
            if (m_Done.TryGetValue(seq, out doneStamp)) return SimResetDecision.Replay;
            doneStamp = 0;
            if (m_InFlight.Contains(seq)) return SimResetDecision.Ignore;
            m_InFlight.Add(seq);
            return SimResetDecision.Execute;
        }

        /// <summary>リセットが終わった。stamp は応答に載せる sim 時刻 [s]。</summary>
        public void Complete(uint seq, double stamp)
        {
            m_InFlight.Remove(seq);
            if (!m_Done.ContainsKey(seq)) m_DoneOrder.Enqueue(seq);
            m_Done[seq] = stamp;
            while (m_DoneOrder.Count > m_Capacity) m_Done.Remove(m_DoneOrder.Dequeue());
        }

        /// <summary>リセットが失敗した。応答は出さない。同じ seq の再送は新しい要求として再実行される。</summary>
        public void Abort(uint seq) { m_InFlight.Remove(seq); }

        /// <summary>frame_id（10 進の seq）を読む。先頭の 0・符号・空白・uint32 を超える値は拒否する（"0" 自体は可）。</summary>
        public static bool TryParseSeq(string frameId, out uint seq)
        {
            seq = 0;
            if (string.IsNullOrEmpty(frameId) || frameId.Length > 10) return false;
            if (frameId.Length > 1 && frameId[0] == '0') return false;
            ulong v = 0;
            foreach (char c in frameId)
            {
                if (c < '0' || c > '9') return false;
                v = v * 10 + (ulong)(c - '0');
            }
            if (v > uint.MaxValue) return false;
            seq = (uint)v;
            return true;
        }
    }
}
