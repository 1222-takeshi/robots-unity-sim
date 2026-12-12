"""mock の背後に置く動きのモデル（ROS に依存しない）。

FirstOrderDelay: 出力 y は、むだ時間 dead_s だけ遅れた目標へ時定数 tau_s の一次遅れで近づく。
  y に標準偏差 noise_std のガウス雑音を足して読み出し、quantum があればその刻みに丸める（SO-101 は 1 カウント）。
時間は呼び出し側が渡す（update(t, target) → read(t)）。内部の刻みは substep_s。
"""
import bisect
import math
import random


class FirstOrderDelay:

    def __init__(self, tau_s, dead_s=0.0, initial=0.0, noise_std=0.0, quantum=0.0, seed=0, substep_s=0.001):
        if not tau_s > 0 or dead_s < 0 or not substep_s > 0:
            raise ValueError('tau_s > 0, dead_s >= 0, substep_s > 0 required')
        self.tau, self.dead, self.noise, self.quantum = tau_s, dead_s, noise_std, quantum
        self.h = substep_s
        self.y = float(initial)
        self.t = 0.0
        self.times, self.targets = [-math.inf], [float(initial)]
        self.rng = random.Random(seed)

    def update(self, t, target):
        """時刻 t に目標を設定する（t は単調増加）。"""
        self.times.append(t)
        self.targets.append(float(target))
        if len(self.times) > 4096:   # 古い履歴は、むだ時間より前のものを 1 つ残して捨てる
            k = bisect.bisect_right(self.times, self.t - self.dead) - 1
            if k > 0:
                del self.times[:k], self.targets[:k]

    def _delayed_target(self, t):
        k = bisect.bisect_right(self.times, t - self.dead) - 1
        return self.targets[max(k, 0)]

    def advance(self, t):
        a = 1.0 - math.exp(-self.h / self.tau)
        while self.t + self.h <= t + 1e-12:
            self.t += self.h
            self.y += (self._delayed_target(self.t) - self.y) * a
        return self.y

    def read(self, t):
        y = self.advance(t)
        if self.noise:
            y += self.rng.gauss(0.0, self.noise)
        if self.quantum:
            y = round(y / self.quantum) * self.quantum
        return y
