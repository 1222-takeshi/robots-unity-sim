// ロボット自身のリンク同士の衝突を無効にする（隣り合うリンクの干渉は Q-8 のモデル検査で扱い、
// 物理の接触では扱わない。床・環境との衝突は有効のまま）。
using UnityEngine;

namespace Robots.Quadruped
{
    public static class QuadrupedSelfCollision
    {
        /// <summary>root 以下のすべての Collider の組で Physics.IgnoreCollision を呼ぶ。戻り値は組の数。</summary>
        public static int IgnoreAll(Transform root)
        {
            var cols = root.GetComponentsInChildren<Collider>(true);
            int pairs = 0;
            for (int i = 0; i < cols.Length; i++)
                for (int j = i + 1; j < cols.Length; j++)
                {
                    Physics.IgnoreCollision(cols[i], cols[j], true);
                    pairs++;
                }
            return pairs;
        }
    }
}
