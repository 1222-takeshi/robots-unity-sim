"""STS3215 のバス（ServoBus の実装）。通信は transport を差し込む（実機は serial_transport、試験は mock）。

transport に必要なもの:
  write(data: bytes)                 送る
  read(n: int, timeout: float)       最大 n バイトを timeout 秒まで待って返す（足りなければ短く返す）
  reset_input_buffer()               受信バッファを捨てる
  close()
"""
import time

from so101_hardware import protocol
from so101_hardware.bus import ServoBus, ServoReading

DEFAULT_TIMEOUT_S = 0.02


class STS3215Bus(ServoBus):

    def __init__(self, transport, timeout_s=DEFAULT_TIMEOUT_S, goal_speed=1000,
                 goal_acc=50, clock=time.monotonic):
        if not 0 <= goal_speed <= protocol.GOAL_SPEED_MAX:
            raise ValueError(
                f'goal_speed out of range: {goal_speed!r} '
                f'(must be 0..{protocol.GOAL_SPEED_MAX})')
        if not 0 <= goal_acc <= protocol.GOAL_ACC_MAX:
            raise ValueError(
                f'goal_acc out of range: {goal_acc!r} '
                f'(must be 0..{protocol.GOAL_ACC_MAX})')
        self.transport = transport
        self.timeout_s = timeout_s
        # 既定値は控えめな値にする（goal_speed 1000 steps/s ≈ 1.5 rad/s、goal_acc 50 = 5000 steps/s^2）。
        # 0 はサーボの最大（上限なし）を意味するので、使うときは明示すること
        self.goal_speed = goal_speed   # steps/s
        self.goal_acc = goal_acc
        self.clock = clock
        self.bad_packets = 0           # チェックサム・形の不正で捨てたパケットの数

    # --- 受信 --------------------------------------------------------------------------
    def _collect(self, n_packets, n_params, echo=b''):
        """有効な応答が n_packets 個そろうまで、または timeout まで受信して bytes を返す（先頭のノイズで取りこぼさない）。

        echo には直前に送った指令パケットを渡す。エコー付きアダプタ（送った指令がそのまま
        受信側にも現れる半二重の変換器）では、受信列の先頭に指令のコピーが現れる。指令と
        応答は形が同じで、エラーバイトが指令バイトと一致する応答はエコーとバイト列では
        区別できないため、「送ったパケットと完全一致する先頭のコピーはエコー」として
        応答に数える前に取り除く。
        """
        deadline = self.clock() + self.timeout_s
        expected = n_packets * protocol.status_length(n_params)
        buf = bytearray()
        while True:
            data = bytes(buf)
            if echo and data.startswith(echo):
                data = data[len(echo):]
            if len(self._parse(data)[0]) >= n_packets:
                return data
            remaining = deadline - self.clock()
            if remaining <= 0:
                return data
            chunk = self.transport.read(max(expected - len(buf), 1), remaining)
            if chunk:
                buf.extend(chunk)

    @staticmethod
    def _parse(data):
        """バイト列から、形とチェックサムが正しい応答パケットを順に取り出す。壊れた部分は読み飛ばす。(パケット, 壊れた数)"""
        out, bad, i = [], 0, 0
        while i + 6 <= len(data):
            if data[i:i + 2] != protocol.HEADER:
                i += 1
                continue
            end = i + 4 + data[i + 3]
            try:
                out.append(protocol.parse_status(data[i:end]))
                i = end
            except protocol.ProtocolError:
                bad += 1
                i += 1   # 1 バイトずつ進めて、手前のノイズに隠れたヘッダーを拾う
        return out, bad

    def _split_packets(self, data):
        out, bad = self._parse(data)
        self.bad_packets += bad
        return out

    # --- ServoBus ----------------------------------------------------------------------
    def ping(self, servo_id):
        packet = protocol.ping(servo_id)
        self.transport.reset_input_buffer()
        self.transport.write(packet)
        for sid, _, _ in self._split_packets(self._collect(1, 0, echo=packet)):
            if sid == servo_id:
                return True
        return False

    def read_states(self, ids):
        ids = list(ids)
        self.transport.reset_input_buffer()
        self.transport.write(protocol.sync_read(protocol.REG_PRESENT_POSITION, 6, ids))
        found = {}
        for sid, err, params in self._split_packets(self._collect(len(ids), 6)):
            if sid in ids and len(params) == 6:
                position = protocol.decode_signed(protocol.from_u16(params[0:2]))
                if abs(position) > protocol.TICKS_PER_REV - 1:
                    self.bad_packets += 1   # 1 回転の範囲外は異常として捨てる（マスクで隠さない）
                    continue
                found[sid] = ServoReading(
                    position=position,
                    speed=protocol.decode_signed(protocol.from_u16(params[2:4])),
                    load=protocol.decode_signed(protocol.from_u16(params[4:6]), bit=10),
                    error=err)
        return found

    def write_goals(self, goals):
        items = []
        for sid, ticks in goals.items():
            ticks = min(max(int(ticks), 0), protocol.TICKS_PER_REV - 1)
            data = (bytes([self.goal_acc]) + protocol.u16(ticks)
                    + protocol.u16(0) + protocol.u16(self.goal_speed))
            items.append((sid, data))
        if items:
            self.transport.write(protocol.sync_write(protocol.REG_ACC, 7, items))

    def set_torque(self, ids, enabled):
        ids = list(ids)
        if ids:
            self.transport.write(protocol.sync_write(
                protocol.REG_TORQUE_ENABLE, 1,
                [(i, bytes([1 if enabled else 0])) for i in ids]))

    def close(self):
        self.transport.close()

    # --- 設定用（サーボ ID の変更など。走行中は使わない）--------------------------------
    def write_register(self, servo_id, address, data):
        """1 台に書き、応答（エラーバイト）を返す。応答がなければ None。"""
        packet = protocol.write(servo_id, address, data)
        self.transport.reset_input_buffer()
        self.transport.write(packet)
        for sid, err, _ in self._split_packets(self._collect(1, 0, echo=packet)):
            if sid == servo_id:
                return err
        return None

    def set_id(self, old_id, new_id):
        """EEPROM の ID を書き換える（ロック解除 → 書き込み → ロック）。新しい ID で ping できれば True。

        new_id が既に答える（衝突）なら ValueError。old_id がロック解除に正常応答しなければ何も書かず False。
        再ロックに正常応答がなければ OSError（ID は変わっていても EEPROM が書き込み可能なまま）。
        """
        protocol.check_servo_id(old_id)   # broadcast のロック解除は全台に効くので、送る前に止める
        if not 1 <= new_id <= protocol.MAX_ID:
            raise ValueError('new id out of range')
        if new_id != old_id and self.ping(new_id):
            raise ValueError(f'id {new_id} is already in use')
        if self.write_register(old_id, protocol.REG_LOCK, b'\x00') != 0:
            return False
        # 応答の ID は機種で違うので、成否は最後の ping で見る
        self.write_register(old_id, protocol.REG_ID, bytes([new_id]))
        if self.write_register(new_id, protocol.REG_LOCK, b'\x01') != 0:
            raise OSError(f'servo {new_id}: could not lock the EEPROM after changing the id')
        return self.ping(new_id)
