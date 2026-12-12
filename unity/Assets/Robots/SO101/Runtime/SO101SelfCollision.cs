// アームのリンク同士の衝突を無効にする（凸包が太って隣り合わないリンクがめり込むのを避ける）。
// 床や環境とアームの衝突は有効のまま（base_link は Immovable なので台座と床の接触は動きに影響しない）。
using UnityEngine;

namespace Robots.SO101
{
    public static class SO101SelfCollision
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
