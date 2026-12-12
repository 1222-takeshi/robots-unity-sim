"""Feetech シリアルバスのパケット（STS3215 が使う SCS/STS 形式）。ROS にも pyserial にも依存しない。

指令パケット: FF FF <ID> <LEN> <INST> <PARAM...> <CHK>        LEN = PARAM の数 + 2
応答パケット: FF FF <ID> <LEN> <ERR>  <PARAM...> <CHK>        LEN = PARAM の数 + 2
CHK = ~(ID + LEN + INST/ERR + ΣPARAM) & 0xFF。多バイトの値は下位バイトが先。
"""
import struct

HEADER = b'\xff\xff'
BROADCAST_ID = 0xFE
MAX_ID = 0xFC
MAX_PARAMS = 250   # 1 パケットの引数の上限。これを超える指令は組み立てずに弾く

GOAL_SPEED_MAX = 3400   # 目標速度レジスタ（46）の上限 [steps/s]（メーカーのレジスタ表による）
GOAL_ACC_MAX = 254      # 加速度レジスタ（41）の上限（1 = 100 steps/s^2）

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_REG_WRITE = 0x04
INST_ACTION = 0x05
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

# STS3215 のレジスタ（アドレス）
REG_ID = 5
REG_BAUD_RATE = 6
REG_MODE = 33
REG_TORQUE_ENABLE = 40
REG_ACC = 41
REG_GOAL_POSITION = 42      # 2 バイト（GOAL_POSITION から GOAL_SPEED の 2 バイト目までを続けて書ける）
REG_GOAL_TIME = 44
REG_GOAL_SPEED = 46
REG_LOCK = 55
REG_PRESENT_POSITION = 56   # 2 バイト。続けて 58 = 速度（2）、60 = 負荷（2）
REG_PRESENT_SPEED = 58
REG_PRESENT_LOAD = 60
REG_PRESENT_VOLTAGE = 62
REG_PRESENT_TEMPERATURE = 63
REG_MOVING = 66

TICKS_PER_REV = 4096
SIGN_BIT = 15   # 位置と速度は 15 ビット目が符号（絶対値 + 符号ビット）

ERR_VOLTAGE = 1
ERR_ANGLE = 2
ERR_OVERHEAT = 4
ERR_OVERELE = 8
ERR_OVERLOAD = 32


def error_names(err):
    """応答のエラーバイトを、立っているビットの名前のリストにする（0 なら空）。"""
    names = (('voltage', ERR_VOLTAGE), ('angle', ERR_ANGLE), ('overheat', ERR_OVERHEAT),
             ('overele', ERR_OVERELE), ('overload', ERR_OVERLOAD))
    out = [n for n, bit in names if err & bit]
    return out + (['unknown'] if err & ~sum(b for _, b in names) else [])


class ProtocolError(Exception):
    """パケットの形・チェックサム・長さ・ID が正しくない。"""


def checksum(body):
    """body = ID, LEN, INST/ERR, PARAM... のバイト列。"""
    return (~sum(body)) & 0xFF


def build_packet(servo_id, instruction, params=b''):
    params = bytes(params)
    if len(params) > MAX_PARAMS:
        raise ValueError(f'too many params: {len(params)} (max {MAX_PARAMS})')
    body = bytes([servo_id, len(params) + 2, instruction]) + params
    return HEADER + body + bytes([checksum(body)])


def _parse_frame(data, expect_id=None):
    """パケット 1 つの形・チェックサム・長さ・宛先を確かめて (id, 指令/エラー, params) にする。"""
    data = bytes(data)
    if len(data) < 6:
        raise ProtocolError(f'packet too short: {len(data)} bytes')
    if data[:2] != HEADER:
        raise ProtocolError('bad header')
    servo_id, length = data[2], data[3]
    if length < 2 or len(data) != length + 4:
        raise ProtocolError(f'length mismatch: LEN={length}, {len(data)} bytes')
    if checksum(data[2:-1]) != data[-1]:
        raise ProtocolError('checksum error')
    if expect_id is not None and servo_id != expect_id:
        raise ProtocolError(f'unexpected id {servo_id} (expected {expect_id})')
    return servo_id, data[4], data[5:-1]


def parse_status(data, expect_id=None):
    """応答パケット 1 つを (id, error, params) にする。形・チェックサム・長さ・ID が違えば ProtocolError。

    形の確認に加えて、応答としてはありえない ID とエラーバイトを弾く。ID は単体宛ての範囲
    （1〜MAX_ID）だけ: broadcast は応答を返さないので、それ以外はエコーで返ってきた指令
    パケットなどを応答と取り違えたものとして捨てる。エラーバイトは最上位ビットが立たない
    ものだけ: 立つ値（SYNC_READ の 0x82 など）は指令バイト側のものである。
    """
    servo_id, err, params = _parse_frame(data, expect_id)
    if not 1 <= servo_id <= MAX_ID:
        raise ProtocolError(f'invalid status id {servo_id}')
    if err > 0x7F:
        raise ProtocolError(f'invalid error byte {err:#04x}')
    return servo_id, err, params


def parse_instruction(data):
    """指令パケット 1 つを (id, instruction, params) にする（mock が受けた指令を読むのに使う）。

    形は応答と同じだが、broadcast 宛てと最上位ビットの立つ指令バイトが指令側の正規の形
    なので、応答側の範囲検証（parse_status）は通さない。
    """
    return _parse_frame(data)


def check_servo_id(servo_id):
    """単体宛ての ID（1〜MAX_ID）か確かめる。broadcast と範囲外は ValueError。"""
    if not 1 <= servo_id <= MAX_ID:
        raise ValueError(f'servo id out of range: {servo_id!r} (must be 1..{MAX_ID})')
    return servo_id


def ping(servo_id):
    return build_packet(servo_id, INST_PING)


def read(servo_id, address, length):
    return build_packet(servo_id, INST_READ, bytes([address, length]))


def write(servo_id, address, data):
    check_servo_id(servo_id)   # broadcast への単体書き込みは全台を壊すので送らない
    return build_packet(servo_id, INST_WRITE, bytes([address]) + bytes(data))


def sync_read(address, length, ids):
    return build_packet(BROADCAST_ID, INST_SYNC_READ, bytes([address, length]) + bytes(ids))


def sync_write(address, length, items):
    """items = [(id, bytes of length), ...]"""
    params = bytearray([address, length])
    for servo_id, data in items:
        check_servo_id(servo_id)
        if len(data) != length:
            raise ValueError(f'servo {servo_id}: expected {length} bytes, got {len(data)}')
        params.append(servo_id)
        params.extend(data)
    return build_packet(BROADCAST_ID, INST_SYNC_WRITE, bytes(params))


def status_length(n_params):
    return 6 + n_params


def encode_signed(value, bit=SIGN_BIT):
    """符号ビット方式で 16 ビットにする。表せる大きさ（±(2^bit - 1)）を超えたら ValueError（折り返さない）。"""
    if abs(value) > (1 << bit) - 1:
        raise ValueError(f'value out of range for sign-bit encoding: {value!r} (bit={bit})')
    if value < 0:
        return (-value) | (1 << bit)
    return value


def decode_signed(raw, bit=SIGN_BIT):
    if raw & (1 << bit):
        return -(raw & ~(1 << bit))
    return raw


def u16(value):
    return struct.pack('<H', value & 0xFFFF)


def from_u16(data):
    return struct.unpack('<H', bytes(data))[0]
