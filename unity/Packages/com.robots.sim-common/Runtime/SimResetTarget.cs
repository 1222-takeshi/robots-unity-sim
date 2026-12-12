// ロボットごとのリセット処理を差し込む基底クラス。ロボットの GameObject に付けて OnReset を実装する。
// 有効な間だけ SimResetService に登録される。複数あれば登録順に 1 つずつ実行される。
// OnReset は IEnumerator（数フレームかかってよい。例: 姿勢を戻して yield return new WaitForFixedUpdate()）。
// 例外を投げると、その要求は失敗（応答なし）になり、呼ぶ側の再送で再実行される。
using System.Collections;
using UnityEngine;

namespace Robots.SimCommon
{
    public abstract class SimResetTarget : MonoBehaviour
    {
        protected virtual void OnEnable() { SimResetService.Register(this); }
        protected virtual void OnDisable() { SimResetService.Unregister(this); }

        /// <summary>ロボットを初期状態に戻す。終わったら IEnumerator を抜ける。</summary>
        public abstract IEnumerator OnReset();
    }
}
