"""STS3215 のレジスタをバイト単位でまねる transport（実機なしで、本物のプロトコルの符号化・復号を通すため）。

ドライバが送ったバイト列を指令パケットとして解釈し、サーボごとのレジスタ表を読み書きして、応答パケットを返す。
動き: トルクが入っているサーボの現在位置が、目標位置へ 1 次遅れ（時定数 tau_s）で近づく。速さは max_speed_ticks_s
（サーボの目標速度レジスタが 0 でなければそちら）で頭打ち。
そのほかの設定:
  dead_time_s  目標位置の指令が現在位置の動きに効き始めるまでの遅れ（むだ時間）。応答そのものは遅れない
  latency_s    指令を受けてから応答が読めるまでの遅れ
  noise_ticks  現在位置に足す雑音の標準偏差 [ticks]
  drop_prob    応答 1 つ（サーボ 1 台ぶん）を捨てる確率
  missing_ids  応答しないサーボ（電源なし・ID 違い・断線のまね）
  errors       （属性）サーボごとの応答のエラーバイト。過熱・過負荷などのまね
時刻は clock / sleep を差し込める（試験で時間を進めるため）。
"""
import random
import time

from so101_hardware import protocol

REG_SIZE = 128


class _Servo:

    def __init__(self, servo_id, start_ticks):
        self.regs = bytearray(REG_SIZE)
        self.regs[protocol.REG_ID] = servo_id
        self.pos = float(start_ticks)
        self.speed = 0.0
        self.last_t = None
        self.goal_events = [(None, float(start_ticks))]   # (時刻, 目標) の列。時刻 None は最初から有効
        self._put16(protocol.REG_GOAL_POSITION, int(start_ticks))
        self._put16(protocol.REG_PRESENT_POSITION, int(start_ticks))

    def _put16(self, addr, v):
        self.regs[addr:addr + 2] = protocol.u16(v)

    def _get16(self, addr):
        return protocol.from_u16(self.regs[addr:addr + 2])


class MockTransport:

    def __init__(self, ids=(1, 2, 3, 4, 5, 6), start_ticks=2048, tau_s=0.05,
                 max_speed_ticks_s=3000.0, dead_time_s=0.0, latency_s=0.0,
                 noise_ticks=0.0, drop_prob=0.0, missing_ids=(), seed=0,
                 clock=time.monotonic, sleep=time.sleep):
        self.servos = {
            i: _Servo(i, start_ticks[i] if isinstance(start_ticks, dict) else start_ticks)
            for i in ids}
        self.tau_s, self.max_speed = tau_s, max_speed_ticks_s
        self.dead_time = dead_time_s
        self.latency_s, self.noise, self.drop_prob = latency_s, noise_ticks, drop_prob
        self.missing = set(missing_ids)
        self.errors = {}      # {id: 応答に載せるエラーバイト}（過熱などのまね。試験で書く）
        self.rng = random.Random(seed)
        self.clock, self.sleep = clock, sleep
        self.rx = []          # (ready_time, bytes)
        self.closed = False
        self.sent = []        # 受けた指令パケット（試験で内容を確かめる）

    # --- transport ---------------------------------------------------------------------
    def write(self, data):
        if self.closed:
            raise OSError('mock transport closed')
        self.sent.append(bytes(data))
        now = self.clock()
        try:
            sid, inst, params = protocol.parse_instruction(data)
        except protocol.ProtocolError:
            return   # 壊れた指令にサーボは答えない
        for reply in self._handle(sid, inst, params, now):
            self.rx.append((now + self.latency_s, reply))

    def read(self, n, timeout):
        deadline = self.clock() + timeout
        buf = bytearray()
        while len(buf) < n:
            now = self.clock()
            while self.rx and self.rx[0][0] <= now and len(buf) < n:
                ready, chunk = self.rx[0]
                take = n - len(buf)
                buf.extend(chunk[:take])
                if take >= len(chunk):
                    self.rx.pop(0)
                else:
                    self.rx[0] = (ready, chunk[take:])
            if len(buf) >= n or now >= deadline:
                break
            wake = self.rx[0][0] if self.rx else deadline
            self.sleep(max(min(wake, deadline) - now, 0.0) + 1e-6)
        return bytes(buf)

    def reset_input_buffer(self):
        self.rx.clear()

    def close(self):
        self.closed = True

    # --- 試験用の操作 ------------------------------------------------------------------
    def goal_ticks(self, servo_id):
        return protocol.decode_signed(self.servos[servo_id]._get16(protocol.REG_GOAL_POSITION))

    def torque(self, servo_id):
        return self.servos[servo_id].regs[protocol.REG_TORQUE_ENABLE]

    def true_position(self, servo_id):
        self._advance(self.servos[servo_id], self.clock())
        return self.servos[servo_id].pos

    # --- サーボのまね ------------------------------------------------------------------
    def _note_goal(self, s, stamp):
        """目標位置レジスタの現在値を、stamp の時刻の指令として履歴に残す（値が変わったときだけ）。

        _write はレジスタを書き換える前に _advance で動きを確定させるので、書き換えの次の
        _advance でここが呼ばれたとき、stamp（= 前回の確定時刻）はその指令が書かれた時刻と一致する。
        """
        goal = float(protocol.decode_signed(s._get16(protocol.REG_GOAL_POSITION)))
        if goal != s.goal_events[-1][1]:
            s.goal_events.append((stamp, goal))

    def _goal_at(self, s, t):
        """時刻 t の時点で有効だった目標（むだ時間ぶん遡って引くためのもの）。"""
        goal = s.goal_events[0][1]
        for et, gv in s.goal_events:
            if et is None or et <= t:
                goal = gv
            else:
                break
        return goal

    def _advance(self, s, now):
        self._note_goal(s, now if s.last_t is None else s.last_t)
        if s.last_t is None:
            s.last_t = now
            return
        dt = now - s.last_t
        t_start = s.last_t
        s.last_t = now
        if dt <= 0:
            return
        torque = s.regs[protocol.REG_TORQUE_ENABLE]
        vmax = float(s._get16(protocol.REG_GOAL_SPEED)) or self.max_speed
        steps = max(1, min(int(dt / 0.002) + 1, 5000))
        h = dt / steps
        start = s.pos
        for k in range(steps):
            if not torque:
                break
            goal = self._goal_at(s, t_start + (k + 0.5) * h - self.dead_time)   # むだ時間ぶん前の目標に追従する
            s.pos += max(-vmax, min(vmax, (goal - s.pos) / self.tau_s)) * h
        s.speed = (s.pos - start) / dt   # 区間の平均の速さ
        # 区間の開始時点ですでに効いていた目標より前の履歴は捨てる
        cutoff = t_start - self.dead_time
        keep = 0
        for idx, (et, _) in enumerate(s.goal_events):
            if et is None or et <= cutoff:
                keep = idx
            else:
                break
        if keep:
            del s.goal_events[:keep]

    def _present(self, s):
        pos = s.pos + (self.rng.gauss(0.0, self.noise) if self.noise else 0.0)
        pos = min(max(round(pos), -protocol.TICKS_PER_REV + 1), protocol.TICKS_PER_REV - 1)
        goal = protocol.decode_signed(s._get16(protocol.REG_GOAL_POSITION))
        load = (int(max(-1000, min(1000, (goal - s.pos) * 2)))
                if s.regs[protocol.REG_TORQUE_ENABLE] else 0)
        return (protocol.u16(protocol.encode_signed(pos))
                + protocol.u16(protocol.encode_signed(int(round(s.speed))))
                + protocol.u16(protocol.encode_signed(load, bit=10)))

    def _refresh(self, s, now):
        self._advance(s, now)
        s.regs[protocol.REG_PRESENT_POSITION:protocol.REG_PRESENT_POSITION + 6] = self._present(s)

    def _alive(self, sid):
        return sid in self.servos and sid not in self.missing

    def _status(self, sid, params=b''):
        if self.rng.random() < self.drop_prob:
            return None
        return protocol.build_packet(sid, self.errors.get(sid, 0), params)   # 応答の 3 バイト目はエラー

    def _handle(self, sid, inst, params, now):
        out = []
        if inst == protocol.INST_SYNC_READ:
            if len(params) < 2:
                return out   # 引数が足りない指令にサーボは答えない
            addr, length = params[0], params[1]
            for i in params[2:]:
                if self._alive(i):
                    s = self.servos[i]
                    self._refresh(s, now)
                    out.append(self._status(i, bytes(s.regs[addr:addr + length])))
        elif inst == protocol.INST_SYNC_WRITE:
            if len(params) < 2:
                return out   # 引数が足りない指令にサーボは答えない
            addr, length = params[0], params[1]
            body = params[2:]
            for k in range(0, len(body) - length, length + 1):
                i, data = body[k], body[k + 1:k + 1 + length]
                if self._alive(i):
                    self._write(self.servos[i], addr, data, now)
        elif sid == protocol.BROADCAST_ID and inst == protocol.INST_WRITE:
            if not params:
                return out   # 宛先アドレスのない指令にサーボは答えない
            for i, s in self.servos.items():   # broadcast の WRITE は全台に適用し、応答は返さない
                if self._alive(i):
                    self._write(s, params[0], params[1:], now)
        elif self._alive(sid):
            s = self.servos[sid]
            if inst == protocol.INST_PING:
                out.append(self._status(sid))
            elif inst == protocol.INST_READ:
                if len(params) < 2:
                    return out   # 引数が足りない指令にサーボは答えない
                self._refresh(s, now)
                out.append(self._status(sid, bytes(s.regs[params[0]:params[0] + params[1]])))
            elif inst == protocol.INST_WRITE:
                if len(params) < 2:
                    return out   # 書くデータのない指令にサーボは答えない
                self._write(s, params[0], params[1:], now)
                out.append(self._status(sid))
                # ID の変更は以後の宛先に効く
                if params[0] == protocol.REG_ID and 1 <= params[1] <= protocol.MAX_ID:
                    if s.regs[protocol.REG_ID] != params[1]:
                        pass   # EEPROM ロック中で、レジスタ自体が書き換わらなかった
                    elif params[1] in self.servos:
                        s.regs[protocol.REG_ID] = sid   # 使用中の ID へは変えない（相手のサーボを消さない）
                    else:
                        self.servos[params[1]] = self.servos.pop(sid)
        return [o for o in out if o is not None]

    def _write(self, s, addr, data, now):
        self._advance(s, now)
        if addr + len(data) > REG_SIZE:
            return
        if s.regs[protocol.REG_LOCK]:
            # EEPROM 領域（REG_TORQUE_ENABLE より手前）はロック中は書き換わらない。
            # REG_LOCK 自体は SRAM 側にあるので、ロックの解除はいつでもできる
            data = bytes(b if addr + i >= protocol.REG_TORQUE_ENABLE else s.regs[addr + i]
                         for i, b in enumerate(data))
        s.regs[addr:addr + len(data)] = data
