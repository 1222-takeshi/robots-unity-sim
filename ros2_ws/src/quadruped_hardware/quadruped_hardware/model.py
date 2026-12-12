"""サーボの動きのモデル（ROS に依存しない）。

ドライバが書いたパルス（カウント）を目標として、パルス→角度変換の背後に
一次遅れ＋むだ時間を置いた「指令→実際の角度」のモデル。量子化はパルス幅の
12 bit 分解能として変換そのものに含まれる（カウントが整数のため、目標角度は
1 カウント刻みになる）。

MG90S の応答特性（時定数・むだ時間）の実測値はまだないため、tau_s と
dead_time_s は仮のパラメータであり、対象値の実測は mini-quadruped 実機側の
ベンチ確認の進行に依存する（設計メモ §9）。mock はこのモデルをそのまま使い、
実機ではドライバ側の状態推定が同じモデルを使う想定（実機の /joint_states は
読み戻しではなく推定になる。設計メモ §4.2）。
"""
import math
import time


class MotionModel:
    """1 関節ぶんの動きのモデル。時刻は clock が単調であることが前提。"""

    def __init__(self, joint, tau_s=0.05, dead_time_s=0.0, clock=time.monotonic):
        if not tau_s > 0 or not math.isfinite(tau_s):
            raise ValueError('tau_s must be finite and > 0')
        if not dead_time_s >= 0 or not math.isfinite(dead_time_s):
            raise ValueError('dead_time_s must be finite and >= 0')
        self.joint, self.tau, self.dead = joint, float(tau_s), float(dead_time_s)
        self.clock = clock
        # 電源投入時の初期値: 較正の中心（rad 0 の位置）。実機の実際の姿勢は
        # 不定であり、推定の置き方として中心に置く（骨格の仮定）。
        self.angle = 0.0
        self.velocity = 0.0
        self._last_t = None
        # (時刻, counts) の列。時刻 None は最初から有効な目標（中心）。
        self._goal_events = [(None, joint.to_counts(0.0))]

    def write(self, counts):
        """目標カウントを受ける（値が変わったときだけ履歴に残す）。"""
        counts = int(counts)
        if counts != self._goal_events[-1][1]:
            self._goal_events.append((self.clock(), counts))

    def _goal_at(self, t):
        """時刻 t の時点で有効だった目標カウント（むだ時間ぶん遡って引くためのもの）。"""
        goal = self._goal_events[0][1]
        for et, gv in self._goal_events:
            if et is None or et <= t:
                goal = gv
            else:
                break
        return goal

    def advance(self, now, powered):
        """時刻 now までモデルを進め、(角度 [rad], 速度 [rad/s]) を返す。

        powered が False の間（出力 OFF）は目標へ向かわず、その場で止まる。
        速度は前回呼び出しからの区間の平均。
        """
        if self._last_t is None:
            self._last_t = now
            return self.angle, 0.0
        dt = now - self._last_t
        if dt <= 0:
            return self.angle, self.velocity
        start = self.angle
        t_start = self._last_t
        self._last_t = now
        if powered:
            steps = max(1, min(int(dt / 0.002) + 1, 5000))
            h = dt / steps
            a = 1.0 - math.exp(-h / self.tau)
            for k in range(steps):
                target = self.joint.to_rad(
                    self._goal_at(t_start + (k + 0.5) * h - self.dead))
                self.angle += (target - self.angle) * a
            # 区間の開始時点ですでに効いていた目標より前の履歴は捨てる
            cutoff = t_start - self.dead
            keep = 0
            for idx, (et, _) in enumerate(self._goal_events):
                if et is None or et <= cutoff:
                    keep = idx
                else:
                    break
            if keep:
                del self._goal_events[:keep]
        self.velocity = (self.angle - start) / dt
        return self.angle, self.velocity
