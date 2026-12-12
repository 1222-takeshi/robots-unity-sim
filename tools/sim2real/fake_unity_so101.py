#!/usr/bin/env python3
"""fake_unity_so101.py - SO-101 の Unity のふりをする擬似クライアント（tools/fake_unity_client.py の拡張）。

Unity なしで、ROS-TCP-Endpoint 越しに SO-101 の sim の入出力を再現する（R-01 / R-05 / R-21 の CI 側）:
  購読 /joint_commands (sensor_msgs/JointState)  → 名前で関節に対応づけ、目標にする（KeepLastTarget 相当）
  出力 /joint_states (sensor_msgs/JointState)    → --rate Hz。関節の位置は目標へ一次遅れ（--tau）で近づく
  出力 /clock (rosgraph_msgs/Clock)              → --clock のとき 100 Hz。/joint_states の stamp もこの時刻（PhysicsTime 相当）
標準ライブラリだけで動く。実際の Unity（Mac）での確認は R-21 の Mac 項目で別に行う。
  --clock-stall-at S     S 秒で /clock を --clock-stall-for 秒止める
  --clock-backward-at S  S 秒で /clock を 1 s 巻き戻す
  --reconnect            Endpoint との接続が切れたら再接続して登録し直す
  --state-file PATH      受けた指令の数と最後の目標を終了時に JSON で書く
"""
import argparse
import json
import math
import os
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from fake_unity_client import ROS2_HEADER, frame_message, frame_syscommand, recvall  # noqa: E402

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']


class Cdr:
    """CDR（little endian）の書き手。整列は encapsulation header の後を 0 とする。"""

    def __init__(self):
        self.b = bytearray()

    def align(self, n):
        self.b.extend(b'\x00' * (-len(self.b) % n))

    def u32(self, v):
        self.align(4)
        self.b += struct.pack('<I', v)

    def i32(self, v):
        self.align(4)
        self.b += struct.pack('<i', v)

    def f64(self, v):
        self.align(8)
        self.b += struct.pack('<d', v)

    def string(self, s):
        raw = s.encode() + b'\x00'
        self.u32(len(raw))
        self.b += raw

    def bytes_(self):
        return ROS2_HEADER + bytes(self.b)


class CdrReader:

    def __init__(self, payload):
        self.p, self.o = payload[4:], 0

    def align(self, n):
        self.o += -self.o % n

    def u32(self):
        self.align(4)
        v = struct.unpack_from('<I', self.p, self.o)[0]
        self.o += 4
        return v

    def i32(self):
        self.align(4)
        v = struct.unpack_from('<i', self.p, self.o)[0]
        self.o += 4
        return v

    def f64(self):
        self.align(8)
        v = struct.unpack_from('<d', self.p, self.o)[0]
        self.o += 8
        return v

    def string(self):
        n = self.u32()
        s = self.p[self.o:self.o + n].rstrip(b'\x00').decode()
        self.o += n
        return s


def encode_joint_state(sec, nsec, names, pos, vel):
    c = Cdr()
    c.i32(sec)
    c.u32(nsec)
    c.string('')
    c.u32(len(names))
    for n in names:
        c.string(n)
    for arr in (pos, vel, []):
        c.u32(len(arr))
        for v in arr:
            c.f64(v)
    return c.bytes_()


def decode_joint_state(payload):
    r = CdrReader(payload)
    r.i32(), r.u32(), r.string()
    names = [r.string() for _ in range(r.u32())]
    pos = [r.f64() for _ in range(r.u32())]
    return names, pos


def encode_clock(sec, nsec):
    c = Cdr()
    c.i32(sec)
    c.u32(nsec)
    return c.bytes_()


class FakeSo101:

    def __init__(self, a):
        self.a = a
        self.pos = {j: 0.0 for j in JOINTS}
        self.vel = {j: 0.0 for j in JOINTS}
        self.target = {j: 0.0 for j in JOINTS}
        self.cmd_count = 0
        self.sock = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.sim_t = 0.0
        self.reconnects = 0

    def log(self, msg):
        print('[%s] %s' % (time.strftime('%H:%M:%S'), msg), flush=True)

    def send(self, chunks):
        with self.lock:
            for c in chunks:
                if c:
                    self.sock.sendall(c)

    def connect(self):
        deadline = time.time() + self.a.connect_timeout
        while True:
            try:
                self.sock = socket.create_connection((self.a.host, self.a.port), timeout=2.0)
                break
            except OSError:
                if time.time() > deadline:
                    raise
                time.sleep(0.3)
        self.sock.settimeout(None)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.send([b'\x00' * 8])
        self.send(frame_syscommand('__publish', {'topic': '/joint_states', 'message_name': 'sensor_msgs/JointState',
                                                  'queue_size': 10, 'latch': False}))
        if self.a.clock:
            self.send(frame_syscommand('__publish', {'topic': '/clock', 'message_name': 'rosgraph_msgs/Clock',
                                                      'queue_size': 10, 'latch': False}))
        self.send(frame_syscommand('__subscribe', {'topic': '/joint_commands', 'message_name': 'sensor_msgs/JointState'}))
        threading.Thread(target=self.reader, args=(self.sock,), daemon=True).start()

    def reader(self, sock):
        try:
            while not self.stop.is_set():
                dlen = struct.unpack('<I', recvall(sock, 4))[0]
                dest = recvall(sock, dlen).decode().rstrip('\x00')
                blen = struct.unpack('<I', recvall(sock, 4))[0]
                body = recvall(sock, blen)
                if dest == '/joint_commands':
                    names, pos = decode_joint_state(body)
                    for n, p in zip(names, pos):
                        if n in self.target and math.isfinite(p):
                            self.target[n] = p
                    self.cmd_count += 1
        except Exception as e:   # noqa: BLE001
            if not self.stop.is_set():
                self.log('reader stopped: %s' % e)
                self.sock = None

    def run(self):
        a = self.a
        self.connect()
        t0 = time.monotonic()
        dt = 1.0 / a.rate
        next_state, next_clock = t0, t0
        last = t0
        stalled_until = 0.0
        did = set()
        while not self.stop.is_set() and (a.duration <= 0 or time.monotonic() - t0 < a.duration):
            now = time.monotonic()
            el = now - t0
            if self.sock is None:
                if not a.reconnect:
                    break
                try:
                    self.connect()
                    self.reconnects += 1
                    self.log('reconnected')
                except OSError:
                    time.sleep(0.3)
                    continue
            h = now - last
            last = now
            for j in JOINTS:
                new = self.pos[j] + (self.target[j] - self.pos[j]) * (1 - math.exp(-h / a.tau))
                self.vel[j] = (new - self.pos[j]) / h if h > 0 else 0.0
                self.pos[j] = new
            if a.clock_stall_at > 0 and el >= a.clock_stall_at and 'stall' not in did:
                did.add('stall')
                stalled_until = now + a.clock_stall_for
            if a.clock_backward_at > 0 and el >= a.clock_backward_at and 'back' not in did:
                did.add('back')
                self.sim_t = max(self.sim_t - 1.0, 0.0)
            clock_running = now >= stalled_until
            try:
                if a.clock and now >= next_clock:
                    next_clock += 0.01
                    if clock_running:
                        self.sim_t += 0.01
                    sec = int(self.sim_t)
                    self.send(frame_message('/clock', [encode_clock(sec, int((self.sim_t - sec) * 1e9))]))
                if now >= next_state:
                    next_state += dt
                    ts = self.sim_t if a.clock else time.time()
                    sec = int(ts)
                    names = list(reversed(JOINTS)) if a.reverse_order else JOINTS
                    self.send(frame_message('/joint_states', [encode_joint_state(
                        sec, int((ts - sec) * 1e9), names, [self.pos[n] for n in names], [self.vel[n] for n in names])]))
            except OSError:
                self.sock = None
            time.sleep(0.001)
        self.stop.set()
        if a.state_file:
            with open(a.state_file, 'w') as f:
                json.dump({'cmd_count': self.cmd_count, 'target': self.target, 'reconnects': self.reconnects}, f)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=10001)
    p.add_argument('--duration', type=float, default=0)
    p.add_argument('--rate', type=float, default=50.0)
    p.add_argument('--tau', type=float, default=0.05)
    p.add_argument('--clock', action='store_true')
    p.add_argument('--clock-stall-at', type=float, default=0)
    p.add_argument('--clock-stall-for', type=float, default=6.0)
    p.add_argument('--clock-backward-at', type=float, default=0)
    p.add_argument('--reverse-order', action='store_true', help='/joint_states の関節の並びを逆順にする')
    p.add_argument('--reconnect', action='store_true')
    p.add_argument('--connect-timeout', type=float, default=15.0)
    p.add_argument('--state-file', default='')
    args = p.parse_args()
    try:
        FakeSo101(args).run()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
