"""PCA9685 + MG90S の mock バス（実機なしでドライバを通すため）。

レジスタの再現はしない（設計メモ §8 の判断事項7で含めないことになった範囲）。
バスの書き込み口（関節ごとのカウント書き込みと、出力の有効/無効）だけを受け、
背後に動きのモデル（model.MotionModel）を置く。

read_states はモデルの真値を返す。mock の /joint_states は真値であり、実機
（MG90S は位置を読み戻せず、/joint_states はドライバ内モデルによる推定になる）
とは意味が違う。この区別は state_kind で表す（mock は 'model_truth'、
実機側のバスは 'estimate' を名乗る想定）。
"""
import time

from quadruped_hardware.model import MotionModel


class MockBus:
    state_kind = 'model_truth'

    def __init__(self, joints, tau_s=0.05, dead_time_s=0.0, clock=time.monotonic):
        self.joints = list(joints)
        self.models = {j.name: MotionModel(j, tau_s, dead_time_s, clock)
                       for j in self.joints}
        self.clock = clock
        self.output_enabled = False
        self.written = []          # (時刻, {name: counts}) 書かれた内容（試験で確かめる）
        self.fail_writes = False   # True で書き込みが OSError（I/O 異常のまね）
        self.closed = False

    # --- バスの書き込み口 ---------------------------------------------------
    def write_goals(self, goals):
        """{name: counts} を書く。"""
        if self.closed:
            raise OSError('mock bus closed')
        if self.fail_writes:
            raise OSError('mock bus write failed (injected)')
        self.written.append((self.clock(), dict(goals)))
        for name, counts in goals.items():
            self.models[name].write(counts)

    def set_output_enabled(self, on):
        if self.closed:
            raise OSError('mock bus closed')
        if self.fail_writes:
            raise OSError('mock bus write failed (injected)')
        self.output_enabled = bool(on)

    def read_states(self):
        """{name: (position [rad], velocity [rad/s])}。モデルの真値。"""
        now = self.clock()
        return {name: m.advance(now, self.output_enabled)
                for name, m in self.models.items()}

    def close(self):
        self.closed = True

    # --- 試験用の操作 -------------------------------------------------------
    def true_position(self, name):
        now = self.clock()
        return self.models[name].advance(now, self.output_enabled)[0]

    def goal_counts(self, name):
        """最後に書かれた目標カウント（書かれていなければ None）。"""
        for _, goals in reversed(self.written):
            if name in goals:
                return goals[name]
        return None
