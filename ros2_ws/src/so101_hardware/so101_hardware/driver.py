"""アームのドライバの本体（ROS に依存しない）。バス・較正・安全の処理をここに集める。

  start()    全サーボが ping に答え、位置が読めることを確かめる（答えない ID があれば MissingServoError）。トルクは入れない。
  command()  目標を受ける。NaN/inf と知らない関節名は捨てる。
  step()     1 周期: 状態を読む → 目標へ向けて最大速度で歩み寄らせた値を書く → 状態を返す。
  shutdown() トルクを切ってバスを閉じる。

安全:
  - 最初の有効な指令が来るまでトルクは切ったまま。入れるときは、現在位置（読んだ生の ticks）をそのまま目標として書いてから入れる
    （飛び出さない）。入れるのは、今の周期で全関節の位置が読めたときだけ（読めない関節があれば、前の周期の値で入れずに保留する）。
    現在位置が較正の範囲外の関節があるときは入れずに OutOfRangeError を出す（境界へクランプすると速度制限を迂回して急に動く）。
    範囲の少し外（許容内）の関節も、境界へクランプせず、生の ticks を保つ。
  - 目標は較正の範囲 [min_rad, max_rad] に切り詰める。書く値は 1 周期あたり max_velocity_rad_s × dt までしか動かさない。
  - 指令が command_timeout_s 来なければ、現在位置を保持する。
  - stamp が command_timeout_s より古い指令は丸ごと捨てる（目標も受信時刻も更新しないので、トルクを入れる契機にもならない）。
  - I/O の停止: 1 回の読み書きが周期の 2 倍を超えたら、または全サーボが周期の 2 倍を超えて応答しなかったら、
    IoStallError を出して止まる（自動再開しない）。個別の関節の無応答は従来どおり stale として数えるだけにする。
    検出したら、その場でトルク OFF の指令を 1 回だけ出す（ラッチ。バスが復旧してもトルクは戻らない）。
    バスが切れていて OFF を書けないときは、その失敗は飲んで IoStallError を優先する
    （送れない切断は fault を出して終了、R-06(d)）。OFF は検出と同一周期に出すので、検出が注入から
    60 ms 以内（I-3 の試験で担保）なら、指令は 100 ms の期限内に収まる。
  - 計測は同期方式（詰まった I/O が戻った時点で検出する）。戻らない I/O は検出できないため、実機では
    transport の読み書きタイムアウトが 100 ms の予算内に収まることが前提になる（R-19 で実機確認する）。
"""
import math
import time


class MissingServoError(RuntimeError):

    def __init__(self, missing):
        self.missing = sorted(missing)
        super().__init__('no reply from servo id(s) ' + ', '.join(str(i) for i in self.missing))


class IoStallError(RuntimeError):
    """I/O の停止を検出した（1 回の読み書きが周期の 2 倍超、または全サーボが周期の 2 倍超無応答）。"""


class OutOfRangeError(RuntimeError):
    """トルクを入れる前の現在位置が較正の範囲外。クランプして飛び出させず、入れるのを拒否する。"""

    def __init__(self, details):
        self.details = details
        super().__init__(
            'joint(s) outside the calibrated range, torque not enabled: '
            + ', '.join(details))


class ArmDriver:

    def __init__(self, bus, joints, max_velocity_rad_s=2.0, command_timeout_s=0.5,
                 nominal_dt_s=0.02, clock=time.monotonic):
        if not max_velocity_rad_s > 0 or not math.isfinite(max_velocity_rad_s):
            raise ValueError('max_velocity_rad_s must be finite and > 0')
        self.bus, self.joints = bus, list(joints)
        self.by_name = {j.name: j for j in self.joints}
        self.max_velocity = max_velocity_rad_s
        self.command_timeout_s = command_timeout_s
        self.nominal_dt_s = nominal_dt_s
        self.clock = clock
        self.target = {}          # name -> rad（受けた目標。範囲に切り詰め済み）
        self.goal = {}            # name -> rad（実際に書いている値）
        self.measured = {}        # name -> (position rad, velocity rad/s)
        self.raw_ticks = {}       # name -> 最後に読んだ位置の生の ticks
        self.stale = {j.name: 0 for j in self.joints}   # 連続して読めなかった周期の数
        self.torque_on = False
        self.last_cmd_t = None
        self.holding = False
        self._last_step_t = None
        self.started = False
        self.io_limit_s = 2.0 * nominal_dt_s   # I/O の停止とみなす上限（周期の 2 倍、R-06(d)）
        self.io_fault = None        # 検出した I/O 停止の理由（str）。None は正常
        self._fault_off_sent = False   # I/O 停止の検出でトルク OFF の指令を出したか（1 回だけ出す）
        self.last_io_s = 0.0        # 最後の I/O 1 回にかかった時間 [s]
        self._last_read_ok_t = None   # 最後に 1 台でも応答を読めた時刻

    def start(self):
        missing = [j.servo_id for j in self.joints if not self.bus.ping(j.servo_id)]
        if missing:
            raise MissingServoError(missing)
        states = self.bus.read_states([j.servo_id for j in self.joints])
        missing = [j.servo_id for j in self.joints if j.servo_id not in states]
        if missing:
            raise MissingServoError(missing)
        self._ingest(states)
        self.goal = {n: p for n, (p, _) in self.measured.items()}
        self._last_read_ok_t = self.clock()
        self.started = True

    def command(self, names, positions, stamp_age_s=None):
        """受けた目標を保存する。(受理した関節名のリスト, 捨てた名前のリスト) を返す。

        stamp_age_s は指令の header.stamp の古さ（受信した時刻との差、秒。node が渡す）。
        command_timeout_s より大きければ、指令全体を古いものとして捨てる。stamp の無い指令は
        鮮度を確かめられないため、node が inf を渡して同じ扱いにしている。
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
            self.holding = False
        return accepted, ignored

    def _ingest(self, states):
        for j in self.joints:
            r = states.get(j.servo_id)
            if r is None:
                self.stale[j.name] += 1
            else:
                self.stale[j.name] = 0
                self.measured[j.name] = (j.to_rad(r.position), j.speed_to_rad_s(r.speed))
                self.raw_ticks[j.name] = r.position

    def _timed_io(self, what, fn, *args):
        """バスの I/O を 1 回呼び、かかった時間を測る。周期の 2 倍を超えたら io_fault に理由を残す。"""
        t0 = self.clock()
        try:
            return fn(*args)
        finally:
            self.last_io_s = self.clock() - t0
            if self.last_io_s > self.io_limit_s and self.io_fault is None:
                self.io_fault = (f'I/O {what} took {self.last_io_s * 1000:.0f} ms '
                                 f'(> {self.io_limit_s * 1000:.0f} ms = 2 cycles)')

    def _torque_off_for_fault(self):
        """I/O の停止を検出したときのトルク OFF。1 回だけ出し、書けないときは例外を飲む。

        送れない切断でも fault（IoStallError）を出して終了するのが正しいので（R-06(d)）、
        OFF の書き込みの失敗で IoStallError を置き換えない。shutdown() の OFF とは別で、
        こちらは検出のついでに即座に出すためのもの。
        """
        if self._fault_off_sent:
            return
        self._fault_off_sent = True
        self.torque_on = False
        try:
            self.bus.set_torque([j.servo_id for j in self.joints], False)
        except Exception:
            pass

    def _raise_io_fault(self):
        if self.io_fault is not None:
            self._torque_off_for_fault()   # 検出したら、その場でトルク OFF の指令を出す（R-06(d)）
            raise IoStallError(self.io_fault)

    def step(self):
        """1 周期。{name: (position, velocity)} を返す（読めなかった関節は直前の値）。"""
        self._raise_io_fault()   # いったん I/O の停止を検出したら、自動では再開しない
        now = self.clock()
        dt = (self.nominal_dt_s if self._last_step_t is None
              else min(max(now - self._last_step_t, 0.0), 0.2))
        self._last_step_t = now
        states = self._timed_io('read', self.bus.read_states, [j.servo_id for j in self.joints])
        self._raise_io_fault()
        self._ingest(states)
        if states:
            self._last_read_ok_t = now
        elif self._last_read_ok_t is not None and now - self._last_read_ok_t > self.io_limit_s:
            self.io_fault = (
                f'no reply from any servo for '
                f'{(now - self._last_read_ok_t) * 1000:.0f} ms '
                f'(> {self.io_limit_s * 1000:.0f} ms = 2 cycles)')
            self._raise_io_fault()

        if (self.last_cmd_t is not None and not self.holding
                and now - self.last_cmd_t > self.command_timeout_s):
            self.holding = True   # 指令が途切れた: 今の位置を保持する
            self.target = {n: p for n, (p, _) in self.measured.items()}

        if self.target and all(n in self.measured for n in self.by_name):
            if not self.torque_on:
                if any(self.stale[n] > 0 for n in self.by_name):
                    return dict(self.measured)   # 今の周期で読めない関節がある: 前の周期の位置でトルクを入れない
                outside = [
                    f'{j.name} {self.measured[j.name][0]:.3f} rad not in '
                    f'[{j.min_rad:.3f}, {j.max_rad:.3f}]'
                    for j in self.joints
                    if not j.contains(self.measured[j.name][0])]
                if outside:
                    raise OutOfRangeError(outside)
                self.goal = {n: p for n, (p, _) in self.measured.items()}
                self._timed_io('write_goals', self.bus.write_goals,
                               {j.servo_id: self.raw_ticks[j.name] for j in self.joints})
                self._raise_io_fault()
                self._timed_io('set_torque', self.bus.set_torque,
                               [j.servo_id for j in self.joints], True)
                self._raise_io_fault()
                self.torque_on = True
            step = self.max_velocity * dt
            for n, t in self.target.items():
                g = self.goal[n]
                self.goal[n] = g + min(max(t - g, -step), step)
            # 目標は範囲内の指令へ向かうだけなので、範囲の少し外の開始位置から内へ動くときも切り詰めない
            self._timed_io(
                'write_goals', self.bus.write_goals,
                {self.by_name[n].servo_id: self.by_name[n].to_ticks(g, clamp=False)
                 for n, g in self.goal.items()})
            self._raise_io_fault()
        return dict(self.measured)

    def fresh_state(self, state):
        """step() の戻り値から、今の周期で読めた関節だけを取り出す（読めなかった関節の直前の値は配信しない）。"""
        return {n: v for n, v in state.items() if self.stale[n] == 0}

    def shutdown(self):
        try:
            self.bus.set_torque([j.servo_id for j in self.joints], False)
        finally:
            self.torque_on = False
            self.bus.close()
