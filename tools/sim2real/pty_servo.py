#!/usr/bin/env python3
"""pty_servo.py - STS3215 のバスを pty で再現する擬似バス（実機なしで transport=serial の本物のコードを通す）。

pty の slave をポートとして開くと、so101_hardware の SerialTransport（pyserial）がそのまま使える。
master 側で指令パケットを組み立て直し、レジスタ再現 mock（so101_hardware.mock.MockTransport）に渡して応答を返す。
異常の注入（faults は動作中に変えられる）:
  delay_s=0.05        応答を遅らせる
  split=True          応答を 2 回に分けて送る（分割受信）
  concat=True         応答を 1 回にまとめて送る（連結受信。複数台の応答は元々連結される）
  drop_next=n         次の n 回の指令に答えない（無応答）
  partial_next=n      次の n 回は応答の後半（サーボ 1 台ぶん以上）を欠落させる
  stale_next=n        次の n 回は、新しい応答の前に前回の応答を付ける（古い応答）
  bad_checksum_next=n / bad_length_next=n / wrong_id_next=n   応答を壊す
  silent_until=T      単調時計の T まで答えない（通信断）
close_master() で本当に切断する（slave 側の read/write が OSError になる）。
  python3 pty_servo.py [--ids 1,2,3,4,5,6]   でポートのパスを表示して待つ（手動確認用）
"""
import os
import select
import sys
import threading
import time
import tty

from so101_hardware import protocol
from so101_hardware.mock import MockTransport


def split_packets(buf):
    """buf から完全なパケットを取り出す。(パケットのリスト, 残り)"""
    out = []
    while True:
        i = buf.find(protocol.HEADER)
        if i < 0 or len(buf) < i + 4:
            return out, bytes(buf[max(i, 0):]) if i >= 0 else b''
        total = buf[i + 3] + 4
        if len(buf) < i + total:
            return out, bytes(buf[i:])
        out.append(bytes(buf[i:i + total]))
        buf = buf[i + total:]


def _split_status(data):
    out = []
    while len(data) >= 6:
        n = data[3] + 4
        out.append(data[:n])
        data = data[n:]
    return out


class PtyServo:

    def __init__(self, ids=(1, 2, 3, 4, 5, 6), start_ticks=2048, **mock_kwargs):
        self.mock = MockTransport(ids=list(ids), start_ticks=start_ticks, **mock_kwargs)
        self.master, self._slave = os.openpty()
        tty.setraw(self._slave)
        tty.setraw(self.master)
        self.path = os.ttyname(self._slave)
        self.faults = {}
        self.requests = []          # (monotonic 時刻, パケット)
        self.last_reply = b''
        self._buf = b''
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    # --- 試験用 ------------------------------------------------------------------------
    def close_master(self):
        """切断のまね: master を閉じる。slave 側は以後 I/O エラーになる。"""
        with self._lock:
            if self.master is None:
                return
            self._stop.set()
            # Keep the fd reserved until the reader can no longer use it.
            self.thread.join()
            try:
                os.close(self.master)
            except OSError:
                pass
            self.master = None

    def close(self):
        self.close_master()
        with self._lock:
            if self._slave is None:
                return
            try:
                os.close(self._slave)
            except OSError:
                pass
            self._slave = None

    # --- 本体 --------------------------------------------------------------------------
    def _take(self, key):
        n = self.faults.get(key, 0)
        if n > 0:
            self.faults[key] = n - 1
            return True
        return False

    def _loop(self):
        while not self._stop.is_set():
            try:
                r, _, _ = select.select([self.master], [], [], 0.01)
                if not r:
                    continue
                data = os.read(self.master, 4096)
            except (OSError, ValueError):
                return
            packets, self._buf = split_packets(self._buf + data)
            for p in packets:
                self.requests.append((time.monotonic(), p))
                self._answer(p)

    def _send(self, data):
        try:
            os.write(self.master, data)
        except OSError:
            self._stop.set()

    def _answer(self, packet):
        self.mock.write(packet)
        reply = self.mock.read(4096, 0.0)
        if time.monotonic() < self.faults.get('silent_until', 0.0) or self._take('drop_next') or not reply:
            return
        statuses = _split_status(reply)
        if self._take('partial_next') and len(statuses) > 1:
            statuses = statuses[:len(statuses) // 2]
        if self._take('bad_checksum_next'):
            statuses[0] = statuses[0][:-1] + bytes([statuses[0][-1] ^ 0xFF])
        if self._take('bad_length_next'):
            s = bytearray(statuses[0])
            s[3] += 3
            statuses[0] = bytes(s)
        if self._take('wrong_id_next'):
            s = bytearray(statuses[0])
            s[2] = (s[2] % 6) + 1
            s[-1] = protocol.checksum(bytes(s[2:-1]))
            statuses[0] = bytes(s)
        data = b''.join(statuses)
        if self._take('stale_next'):
            data = self.last_reply + data
        self.last_reply = b''.join(_split_status(reply))
        delay = self.faults.get('delay_s', 0.0)
        if delay:
            time.sleep(delay)
        if self.faults.get('split') and len(data) > 2:
            self._send(data[:len(data) // 2])
            time.sleep(0.005)
            self._send(data[len(data) // 2:])
        else:
            self._send(data)


def main():
    ids = [int(x) for x in (sys.argv[sys.argv.index('--ids') + 1].split(',') if '--ids' in sys.argv else '1,2,3,4,5,6'.split(','))]
    s = PtyServo(ids)
    print(s.path, flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
