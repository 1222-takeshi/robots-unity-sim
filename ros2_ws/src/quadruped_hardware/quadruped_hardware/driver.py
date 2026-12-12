"""4脚ドライバの本体（ROS に依存しない）。バス・較正・安全の処理をここに集める。

  start()    出力 OFF の待機に入り、状態源から初期状態を読む。PCA9685 は
             書き込み専用で応答確認ができないため、SO-101 のような ping の
             確認はない（起動の確認は「出力 OFF で待機できること」まで）。
  command()  目標を受ける。NaN/inf と知らない関節名は捨てる。
  step()     1 周期: 状態を読む → 目標へ向けて最大速度で歩み寄らせた値を書く
             → 状態を返す。
  shutdown() 出力を切ってバスを閉じる。

安全（共通基盤の安全コアの継承。設計メモ §3）:
  - 最初の有効な指令が来るまで出力は切ったまま。入れるときは、現在位置
    （mock ではモデルの真値、実機では推定）をそのまま目標として書いてから
    入れる（飛び出さない）。現在位置が較正の範囲外の関節があるときは入れずに
    OutOfRangeError を出す（境界へクランプすると速度制限を迂回して急に動く）。
  - 目標は較正の範囲 [min_rad, max_rad] に切り詰める。書く値は 1 周期あたり
    max_velocity_rad_s × dt までしか動かさない。
  - 指令が command_timeout_s 来なければ安全状態へ移る。安全状態の「内容」は
    設計上の判断事項（設計メモ §8 の項目2: 現在位置保持／伏せ姿勢への移行／
    即トルク OFF）で未決定のため、骨格では _safe_state_targets() を差し替え点
    として残し、仮の実装（現在位置の保持）だけを置く。内容は決めていない。
  - 指令の header.stamp が command_timeout_s より古いものと、stamp の無い
    指令は丸ごと捨てる（鮮度を確かめられないため。目標も受信時刻も更新
    しないので、出力を入れる契機にもならない）。
  - I/O 異常: 1 回の読み書きが周期の 2 倍を超えた、またはバスが OSError を
    返したら、その場で出力 OFF の指令を 1 回だけ出し、IoStallError で止まる
    （自動再開しない。OFF を書けないときはその失敗を飲んで IoStallError を
    優先する）。計測は同期方式（詰まった I/O が戻った時点で検出する）。

状態の意味: MG90S は位置を読み戻せない（PCA9685 は出力専用）ため、実機の
/joint_states は「最後の指令＋ドライバ内の動きのモデルによる推定」になる。
mock の状態はモデルの真値。区別はバスの state_kind で表す（設計メモ §4.2）。
"""
import math
import time


class IoStallError(RuntimeError):
    """I/O 異常を検出した（1 回の読み書きが周期の 2 倍超、またはバスの OSError）。"""


class OutOfRangeError(RuntimeError):
    """出力を入れる前の現在位置が較正の範囲外。クランプして飛び出させず、入れるのを拒否する。"""

    def __init__(self, details):
        self.details = details
        super().__init__(
            'joint(s) outside the calibrated range, output not enabled: '
            + ', '.join(details))


class QuadrupedDriver:

    def __init__(self, bus, joints, max_velocity_rad_s=2.0, command_timeout_s=0.5,
                 nominal_dt_s=0.02, clock=time.monotonic):
        if not max_velocity_rad_s > 0 or not math.isfinite(max_velocity_rad_s):
            raise ValueError('max_velocity_rad_s must be finite and > 0')
        if not command_timeout_s > 0 or not math.isfinite(command_timeout_s):
            raise ValueError('command_timeout_s must be finite and > 0')
        self.bus, self.joints = bus, list(joints)
        self.by_name = {j.name: j for j in self.joints}
        self.max_velocity = max_velocity_rad_s
        self.command_timeout_s = command_timeout_s
        self.nominal_dt_s = nominal_dt_s
        self.clock = clock
        self.target = {}          # name -> rad（受けた目標。範囲に切り詰め済み）
        self.goal = {}            # name -> rad（実際に書いている値）
        self.measured = {}        # name -> (position rad, velocity rad/s)
        self.output_on = False
        self.in_safe_state = False
        self.last_cmd_t = None
        self._last_step_t = None
        self.started = False
        self.io_limit_s = 2.0 * nominal_dt_s   # I/O 異常とみなす上限（周期の 2 倍、R-06(d)）
        self.io_fault = None        # 検出した I/O 異常の理由（str）。None は正常
        self._fault_off_sent = False   # I/O 異常の検出で出力 OFF を出したか（1 回だけ出す）
        self.last_io_s = 0.0        # 最後の I/O 1 回にかかった時間 [s]

    def start(self):
        """出力 OFF の待機に入る。状態源から初期状態を読み、目標を現在位置に置く。"""
        states = self._timed_io('read', self.bus.read_states)
        self._raise_io_fault()
        self.measured = dict(states)
        self.goal = {n: p for n, (p, _) in self.measured.items()}
        self.started = True

    def command(self, names, positions, stamp_age_s=None):
        """受けた目標を保存する。(受理した関節名のリスト, 捨てた名前のリスト) を返す。

        stamp_age_s は指令の header.stamp の古さ（受信した時刻との差、秒。node が渡す）。
        command_timeout_s より大きければ、指令全体を古いものとして捨てる。stamp の無い
        指令は鮮度を確かめられないため、node が inf を渡して同じ扱いにしている。
        """
        if stamp_age_s is not None and stamp_age_s > self.command_timeout_s:
            return [], list(names)
        accepted, ignored = [], []
        for n, p in zip(names, positions):
            if n not in self.by_name:
                ignored.append(n)
            elif math.isfinite(p):
                self.target[n] = self.by_name[n].clamp(float(p))
                accepted.append(n)
            else:
                ignored.append(n)
        if accepted:
            self.last_cmd_t = self.clock()
            self.in_safe_state = False
        return accepted, ignored

    def _safe_state_targets(self):
        """安全状態の目標（差し替え点）。

        安全状態の内容は設計上の判断事項（設計メモ §8 の項目2）で未決定。
        骨格の仮の実装は現在位置の保持とし、内容が決まったらここだけを
        差し替える（伏せ姿勢への移行なら、その姿勢の目標を返す形になる）。
        """
        return {n: p for n, (p, _) in self.measured.items()}

    def _timed_io(self, what, fn, *args):
        """バスの I/O を 1 回呼び、かかった時間を測る。

        周期の 2 倍を超えたら io_fault に理由を残す。バスの OSError は
        io_fault に理由を残して None を返す（呼び出し側が _raise_io_fault で
        出力 OFF と IoStallError に変える）。
        """
        t0 = self.clock()
        try:
            return fn(*args)
        except OSError as e:
            if self.io_fault is None:
                self.io_fault = f'I/O {what} failed: {e!r}'
            return None
        finally:
            self.last_io_s = self.clock() - t0
            if self.last_io_s > self.io_limit_s and self.io_fault is None:
                self.io_fault = (f'I/O {what} took {self.last_io_s * 1000:.0f} ms '
                                 f'(> {self.io_limit_s * 1000:.0f} ms = 2 cycles)')

    def _output_off_for_fault(self):
        """I/O 異常を検出したときの出力 OFF。1 回だけ出し、書けないときは例外を飲む。

        送れない切断でも fault（IoStallError）を出して終了するのが正しいので、
        OFF の書き込みの失敗で IoStallError を置き換えない。shutdown() の OFF
        とは別で、こちらは検出のついでに即座に出すためのもの。
        """
        if self._fault_off_sent:
            return
        self._fault_off_sent = True
        self.output_on = False
        try:
            self.bus.set_output_enabled(False)
        except Exception:
            pass

    def _raise_io_fault(self):
        if self.io_fault is not None:
            self._output_off_for_fault()   # 検出したら、その場で出力 OFF の指令を出す
            raise IoStallError(self.io_fault)

    def step(self):
        """1 周期。{name: (position, velocity)} を返す。"""
        self._raise_io_fault()   # いったん I/O 異常を検出したら、自動では再開しない
        now = self.clock()
        dt = (self.nominal_dt_s if self._last_step_t is None
              else min(max(now - self._last_step_t, 0.0), 0.2))
        self._last_step_t = now
        states = self._timed_io('read', self.bus.read_states)
        self._raise_io_fault()
        self.measured = dict(states)

        if (self.last_cmd_t is not None and not self.in_safe_state
                and now - self.last_cmd_t > self.command_timeout_s):
            self.in_safe_state = True   # 指令が途切れた: 安全状態へ移る（内容は差し替え点）
            self.target = self._safe_state_targets()

        if self.target:
            if not self.output_on:
                outside = [
                    f'{j.name} {self.measured[j.name][0]:.3f} rad not in '
                    f'[{j.min_rad:.3f}, {j.max_rad:.3f}]'
                    for j in self.joints
                    if not j.contains(self.measured[j.name][0])]
                if outside:
                    raise OutOfRangeError(outside)
                self.goal = {n: p for n, (p, _) in self.measured.items()}
                self._timed_io(
                    'write_goals', self.bus.write_goals,
                    {j.name: j.to_counts(self.measured[j.name][0], clamp=False)
                     for j in self.joints})
                self._raise_io_fault()
                self._timed_io('set_output', self.bus.set_output_enabled, True)
                self._raise_io_fault()
                self.output_on = True
            step = self.max_velocity * dt
            for n, t in self.target.items():
                g = self.goal[n]
                self.goal[n] = g + min(max(t - g, -step), step)
            # 目標は範囲内の指令へ向かうだけなので、範囲の少し外の開始位置から内へ
            # 動くときも切り詰めない
            self._timed_io(
                'write_goals', self.bus.write_goals,
                {n: self.by_name[n].to_counts(g, clamp=False)
                 for n, g in self.goal.items()})
            self._raise_io_fault()
        return dict(self.measured)

    def shutdown(self):
        try:
            self.bus.set_output_enabled(False)
        finally:
            self.output_on = False
            self.bus.close()
