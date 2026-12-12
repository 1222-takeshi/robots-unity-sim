"""replay の厳密な再現用 harness（R-08 a）。DDS も実時間も使わない固定刻み。ROS に依存しない。

入力 bag を events = [(t, names, values)]（t は秒、昇順）にしたものを、その順に driver へ渡し、dt ごとに tick() を呼ぶ。
同じ入力・同じ設定なら出力の全要素がビット一致する。bag の読み書きは bag_io.py（rosbag2_py を使う）。
"""
import hashlib
import struct


class SimClock:
    """driver の鮮度判定に渡す時計。harness が進める。"""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def run_harness(command, tick, clock, events, dt, t_end):
    """command(names, values), tick(t) -> dict[str, float]。出力は [(t, ((key, value), ...))]。"""
    rows, i, k = [], 0, 0
    events = sorted(events, key=lambda e: e[0])
    while k * dt <= t_end + 1e-12:
        t = k * dt
        clock.t = t
        while i < len(events) and events[i][0] <= t + 1e-12:
            command(events[i][1], events[i][2])
            i += 1
        state = tick(t)
        rows.append((t, tuple(sorted(state.items()))))
        k += 1
    return rows


def digest(rows):
    """出力の全要素のビット列の SHA-256（件数も含む）。"""
    h = hashlib.sha256()
    h.update(struct.pack('<q', len(rows)))
    for t, items in rows:
        h.update(struct.pack('<d', t))
        for key, v in items:
            h.update(key.encode())
            h.update(struct.pack('<d', float(v)))
    return h.hexdigest()
