#!/usr/bin/env python3
"""
fake_unity_client.py - Unity (ROS-TCP-Connector v0.7.x, ROS2 モード) のふりをする擬似クライアント

目的: Unity エディタを使わずに、ROS-TCP-Endpoint (main-ros2, v0.7.0) 側が
  (1) Unity からの publish (/unity_ping, std_msgs/String) を ROS 2 に流せるか
  (2) ROS 2 の /cmd_vel (geometry_msgs/Twist) を Unity 側へ転送できるか
  (3) 任意: /f1/rtt_ping -> topic_tools relay -> /f1/rtt_pong の往復遅延（--rtt-seconds）
を確認する。Python 3.8+ の標準ライブラリだけで動く（ROS のインストール不要）。
Mac のホスト側（Docker の外）からそのまま実行できる。

プロトコル（出典: ROS-TCP-Endpoint タグ ROS2v0.7.0 (= main-ros2 54c1a64) の ros_tcp_endpoint/client.py,
tcp_sender.py, server.py、および ROS-TCP-Connector v0.7.0 の ROSConnection.cs,
MessageSerializer.cs, SysCommand.cs, TopicMessageSender.cs）:
  1フレーム = [uint32 LE: 宛先長][宛先 UTF-8][uint32 LE: 本文長][本文]
  - Unity -> Endpoint (ROS2 モード): 宛先文字列は長さ+1 で末尾に NUL を付ける
    （MessageSerializer.Write(string)）。Endpoint は rstrip("\\x00") する。
  - 宛先が "__" で始まるものはシステムコマンド。本文は JSON + NUL
    （WriteUnaligned。Endpoint は decode()[:-1] で末尾1文字を落とす）。
      __publish   {"topic","message_name","queue_size","latch"}
      __subscribe {"topic","message_name"}
  - 宛先が空（8バイトのゼロ）はキープアライブ。
  - 通常トピックの本文は CDR（先頭に ROS2 encapsulation header 00 01 00 00）。
  - Endpoint -> Unity: 接続直後に "__handshake" {"version":"v0.7.0","metadata":"{\\"protocol\\": \\"ROS2\\"}"}。
    __log/__warn/__error はログ、/cmd_vel などは CDR 本文（NUL なし）。
"""
import argparse
import json
import socket
import struct
import sys
import threading
import time

ROS2_HEADER = b"\x00\x01\x00\x00"  # CDR little-endian encapsulation (k_Ros2Header)


# 以下の frame_* / cdr_* は「チャンクのリスト」を返す。Connector v0.7.0 の MessageSerializer は
# フィールドごとに byte[] を List に積み、SendTo() でそれぞれ別々に stream.Write() する。
# --write-mode split（既定）はこれを再現し（TCP_NODELAY なし + 小さな write の連続 = Nagle の影響を受ける）、
# --write-mode single は1フレームを1回の sendall にまとめる。


def frame_str(s: str):
    """Connector の MessageSerializer.Write(string)（ROS2）と同じ: len+1, bytes, NUL の3チャンク。
    宛先は frame 先頭なので Align(4) によるパディングは発生しない。"""
    b = s.encode("utf-8")
    return [struct.pack("<I", len(b) + 1), b, b"\x00"]


def frame_syscommand(cmd: str, params: dict):
    return frame_str(cmd) + frame_str(json.dumps(params, separators=(",", ":")))


def cdr_string_msg(text: str):
    """std_msgs/String の CDR（encapsulation header + uint32 len(+NUL) + bytes + NUL）。"""
    b = text.encode("utf-8")
    return [ROS2_HEADER, struct.pack("<I", len(b) + 1), b, b"\x00"]


def cdr_header_msg(sec: int, nanosec: int, frame_id: str):
    """std_msgs/Header（ROS2）: int32 sec, uint32 nanosec, string frame_id。header 後 offset 0 から 4 バイト境界で整列済み。"""
    b = frame_id.encode("utf-8")
    return [ROS2_HEADER, struct.pack("<i", sec), struct.pack("<I", nanosec),
            struct.pack("<I", len(b) + 1), b, b"\x00"]


def frame_message(topic: str, payload_chunks):
    n = sum(len(c) for c in payload_chunks)
    return frame_str(topic) + [struct.pack("<I", n)] + list(payload_chunks)


def decode_header(payload: bytes):
    sec, nsec, n = struct.unpack_from("<iII", payload, 4)
    frame_id = payload[16:16 + n].rstrip(b"\x00").decode("utf-8", "replace")
    return sec, nsec, frame_id


def decode_twist(payload: bytes):
    """geometry_msgs/Twist: header(4) + 6 x float64（header 後の offset 0 から 8 バイト境界）。"""
    if len(payload) < 4 + 48:
        raise ValueError("Twist payload too short: %d bytes" % len(payload))
    if payload[1] != 0x01:
        raise ValueError("Big-endian CDR は未対応: header=%r" % payload[:4])
    return struct.unpack_from("<6d", payload, 4)


def decode_string(payload: bytes) -> str:
    n = struct.unpack_from("<I", payload, 4)[0]
    return payload[8:8 + n].rstrip(b"\x00").decode("utf-8", "replace")


def recvall(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise IOError("connection closed by endpoint")
        buf += chunk
    return bytes(buf)


class FakeUnity:
    def __init__(self, args):
        self.a = args
        self.sock = None
        self.lock = threading.Lock()
        self.last_send = 0.0
        self.handshake_ok = None
        self.handshake = None
        self.cmd_vel_count = 0
        self.ping_count = 0
        self.errors = []
        self.stop = threading.Event()
        self.rtt_samples = []
        self.cmd_vel_times = []
        self.rtt_sent = 0

    def log(self, msg):
        print("[%s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)

    def send(self, chunks):
        if isinstance(chunks, (bytes, bytearray)):
            chunks = [bytes(chunks)]
        with self.lock:
            if self.a.write_mode == "split":
                for c in chunks:
                    if c:
                        self.sock.sendall(c)
            else:
                self.sock.sendall(b"".join(chunks))
            self.last_send = time.time()

    def reader(self):
        try:
            while not self.stop.is_set():
                dlen = struct.unpack("<I", recvall(self.sock, 4))[0]
                dest = recvall(self.sock, dlen).decode("utf-8").rstrip("\x00")
                blen = struct.unpack("<I", recvall(self.sock, 4))[0]
                body = recvall(self.sock, blen)
                self.on_frame(dest, body)
        except Exception as e:  # noqa
            if not self.stop.is_set():
                self.log("reader stopped: %s" % e)
                self.errors.append(str(e))
                self.stop.set()

    def on_frame(self, dest, body):
        if dest == "__handshake":
            hs = json.loads(body.decode("utf-8"))
            meta = json.loads(hs.get("metadata", "{}"))
            self.handshake = hs
            ver = hs.get("version", "")
            proto = meta.get("protocol")
            # Connector v0.7.0 の判定と同じ: version が "v0.7." で始まり、protocol == "ROS2"
            self.handshake_ok = ver.startswith("v0.7.") and proto == "ROS2"
            self.log("handshake: version=%s protocol=%s -> %s" % (ver, proto, "OK" if self.handshake_ok else "NG"))
        elif dest in ("__log", "__warn", "__error"):
            text = json.loads(body.decode("utf-8")).get("text", "")
            self.log("endpoint %s: %s" % (dest[2:], text))
            if dest == "__error":
                self.errors.append(text)
        elif dest == "__topic_list":
            self.log("topic_list: %s" % body.decode("utf-8")[:300])
        elif dest == self.a.rtt_pong_topic:
            now = time.time()
            sec, nsec, fid = decode_header(body)
            rtt_ms = (now - (sec + nsec * 1e-9)) * 1000.0
            self.rtt_samples.append(rtt_ms)
        elif dest == self.a.sub_topic:
            try:
                v = decode_twist(body)
                self.cmd_vel_count += 1
                self.cmd_vel_times.append(time.time())
                self.log("RECV %s #%d linear=(%.3f, %.3f, %.3f) angular=(%.3f, %.3f, %.3f)"
                         % ((dest, self.cmd_vel_count) + v))
            except ValueError as e:
                self.log("RECV %s (decode error: %s) raw=%s" % (dest, e, body.hex()))
        else:
            self.log("RECV %s (%d bytes)" % (dest, len(body)))

    def run(self):
        a = self.a
        self.log("connecting to %s:%d ..." % (a.host, a.port))
        self.sock = socket.create_connection((a.host, a.port), timeout=a.connect_timeout)
        self.sock.settimeout(None)
        if a.nodelay:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.log("write_mode=%s TCP_NODELAY=%s" % (a.write_mode, a.nodelay))
        threading.Thread(target=self.reader, daemon=True).start()
        # Unity と同じく接続直後にキープアライブ、続いて登録
        self.send(b"\x00" * 8)
        self.send(frame_syscommand("__publish", {"topic": a.pub_topic, "message_name": "std_msgs/String",
                                                  "queue_size": 10, "latch": False}))
        self.send(frame_syscommand("__subscribe", {"topic": a.sub_topic, "message_name": "geometry_msgs/Twist"}))
        self.log("registered publisher %s (std_msgs/String) and subscriber %s (geometry_msgs/Twist)"
                 % (a.pub_topic, a.sub_topic))
        if a.rtt_seconds > 0:
            self.send(frame_syscommand("__publish", {"topic": a.rtt_ping_topic, "message_name": "std_msgs/Header",
                                                      "queue_size": 10, "latch": False}))
            self.send(frame_syscommand("__subscribe", {"topic": a.rtt_pong_topic, "message_name": "std_msgs/Header"}))
            self.log("RTT mode: %s -> (relay) -> %s at %.0f Hz for %.0f s (after %.0f s warm-up)"
                     % (a.rtt_ping_topic, a.rtt_pong_topic, a.rtt_rate, a.rtt_seconds, a.rtt_warmup))
        t0 = time.time()
        next_pub = t0 + 0.5
        rtt_start = t0 + a.rtt_warmup
        rtt_end = rtt_start + a.rtt_seconds
        next_rtt = rtt_start
        while not self.stop.is_set():
            now = time.time()
            if a.duration > 0 and now - t0 >= a.duration:
                break
            if a.until_cmd_vel and self.cmd_vel_count >= a.until_cmd_vel:
                break
            if a.rtt_seconds > 0 and now >= rtt_end + 1.0 and a.duration == 0:
                break  # RTT 計測を終えたら（duration 未指定なら）終了
            if a.rtt_seconds > 0 and rtt_start <= now < rtt_end and now >= next_rtt:
                self.rtt_sent += 1
                sec = int(now)
                self.send(frame_message(a.rtt_ping_topic, cdr_header_msg(sec, int((now - sec) * 1e9), str(self.rtt_sent))))
                next_rtt += 1.0 / a.rtt_rate
                if next_rtt < now:  # 遅れたら追いつこうとせずに間引く
                    next_rtt = now + 1.0 / a.rtt_rate
                continue
            if now >= next_pub:
                self.ping_count += 1
                text = "%s #%d t=%.3f" % (a.text, self.ping_count, now)
                self.send(frame_message(a.pub_topic, cdr_string_msg(text)))
                self.log("SEND %s: %s" % (a.pub_topic, text))
                next_pub += 1.0 / a.rate
            elif now - self.last_send > 1.0:  # Connector の KeepaliveTime 既定値 1 秒
                self.send(b"\x00" * 8)
            time.sleep(0.001 if a.rtt_seconds > 0 else 0.02)
        self.stop.set()
        try:
            self.sock.close()
        except OSError:
            pass

    def rtt_report(self):
        if self.a.rtt_seconds <= 0:
            return None
        xs = sorted(self.rtt_samples)
        def pct(q):
            if not xs:
                return float("nan")
            return xs[min(len(xs) - 1, int(round(q * (len(xs) - 1))))]
        rep = {"sent": self.rtt_sent, "received": len(xs),
               "loss_pct": (100.0 * (1 - len(xs) / self.rtt_sent)) if self.rtt_sent else None,
               "p50_ms": pct(0.50), "p95_ms": pct(0.95), "p99_ms": pct(0.99), "max_ms": xs[-1] if xs else None,
               "write_mode": self.a.write_mode, "nodelay": self.a.nodelay,
               "host": self.a.host, "port": self.a.port}
        print("=== RTT: sent=%(sent)d received=%(received)d loss=%(loss_pct)s%% p50=%(p50_ms).2fms p95=%(p95_ms).2fms "
              "p99=%(p99_ms).2fms max=%(max_ms)sms (write_mode=%(write_mode)s nodelay=%(nodelay)s)" % rep, flush=True)
        if self.a.rtt_json:
            with open(self.a.rtt_json, "w") as f:
                json.dump(rep, f, indent=2)
        return rep

    def max_window(self, window=10.0):
        """任意の連続 window 秒に受信した /cmd_vel の最大件数（AC-F1-2: 10Hz で 10 秒間に 95 件以上）。"""
        ts, best, j = self.cmd_vel_times, 0, 0
        for i in range(len(ts)):
            while ts[i] - ts[j] > window:
                j += 1
            best = max(best, i - j + 1)
        return best

    def summary(self):
        if self.cmd_vel_count:
            print("=== CMD_VEL: total=%d max_in_any_10s_window=%d" % (self.cmd_vel_count, self.max_window()), flush=True)
        rep = self.rtt_report()
        ok = bool(self.handshake_ok) and self.ping_count > 0 and not self.errors
        if self.a.require_cmd_vel:
            ok = ok and self.cmd_vel_count > 0
        if rep is not None:
            ok = ok and rep["received"] > 0
        print("=== SUMMARY: handshake=%s pings_sent=%d cmd_vel_received=%d errors=%d -> %s"
              % (self.handshake_ok, self.ping_count, self.cmd_vel_count, len(self.errors), "PASS" if ok else "FAIL"),
              flush=True)
        return 0 if ok else 1


def main():
    p = argparse.ArgumentParser(description="ROS-TCP-Endpoint 用の擬似 Unity クライアント（ROS2 モード）")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=10000, help="ros-humble=10000, ros-jazzy=10001")
    p.add_argument("--pub-topic", default="/unity_ping")
    p.add_argument("--sub-topic", default="/cmd_vel")
    p.add_argument("--text", default="hello from fake_unity_client")
    p.add_argument("--rate", type=float, default=1.0, help="publish rate [Hz]")
    p.add_argument("--duration", type=float, default=0, help="秒。0 なら Ctrl-C まで")
    p.add_argument("--until-cmd-vel", type=int, default=0, help="/cmd_vel を N 回受けたら終了")
    p.add_argument("--require-cmd-vel", action="store_true", help="/cmd_vel を1回も受けなければ FAIL")
    p.add_argument("--connect-timeout", type=float, default=5.0)
    p.add_argument("--write-mode", choices=["split", "single"], default="split",
                   help="split=上流 Connector v0.7.0 と同じくフィールドごとに write（既定） / single=1フレーム1回")
    p.add_argument("--nodelay", action="store_true", help="TCP_NODELAY を設定（hijimasa フォーク d85ed998 相当）")
    p.add_argument("--rtt-seconds", type=float, default=0, help=">0 で RTT 計測（ROS 側で topic_tools relay が必要）")
    p.add_argument("--rtt-rate", type=float, default=100.0)
    p.add_argument("--rtt-warmup", type=float, default=3.0)
    p.add_argument("--rtt-ping-topic", default="/f1/rtt_ping")
    p.add_argument("--rtt-pong-topic", default="/f1/rtt_pong")
    p.add_argument("--rtt-json", default="", help="RTT 集計を JSON で保存するパス")
    args = p.parse_args()
    c = FakeUnity(args)
    try:
        c.run()
    except KeyboardInterrupt:
        c.stop.set()
    except OSError as e:
        print("connect/send failed: %s" % e, flush=True)
        c.errors.append(str(e))
    sys.exit(c.summary())


if __name__ == "__main__":
    main()
