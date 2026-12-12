"""Feetech プロトコルの符号化・復号を、手計算したバイト列と照合する。

仕様と参照実装: https://github.com/ftservo/FTServo_Python （scservo_sdk/scservo_def.py、sms_sts.py）
チェックサム = ~(ID + LEN + INST + ΣPARAM) & 0xFF。レジスタのアドレスはそこの STS 系の表に合わせてある。
"""
import pytest

from so101_hardware import protocol as P


@pytest.mark.parametrize('packet, expected', [
    (P.ping(1), 'ff ff 01 02 01 fb'),
    (P.ping(2), 'ff ff 02 02 01 fa'),
    (P.ping(0xFE), 'ff ff fe 02 01 fe'),
    (P.read(1, 56, 2), 'ff ff 01 04 02 38 02 be'),
    (P.read(3, 56, 6), 'ff ff 03 04 02 38 06 b8'),
    (P.write(1, 40, b'\x01'), 'ff ff 01 04 03 28 01 ce'),
    (P.write(2, 40, b'\x00'), 'ff ff 02 04 03 28 00 ce'),
    (P.write(1, 42, b'\x00\x08'), 'ff ff 01 05 03 2a 00 08 c4'),
    # ID 1 を位置 2048 へ: acc 0、位置、時間 0、速度 0（WritePosEx と同じ並び）
    (P.write(1, 41, b'\x00\x00\x08\x00\x00\x00\x00'), 'ff ff 01 0a 03 29 00 00 08 00 00 00 00 c0'),
    (P.sync_read(56, 6, [1, 2, 3]), 'ff ff fe 07 82 38 06 01 02 03 34'),
    (P.sync_read(56, 6, [1]), 'ff ff fe 05 82 38 06 01 3b'),
    (P.sync_write(40, 1, [(1, b'\x01'), (2, b'\x01')]), 'ff ff fe 08 83 28 01 01 01 02 01 48'),
    (P.sync_write(42, 2, [(1, b'\x00\x08')]), 'ff ff fe 07 83 2a 02 01 00 08 42'),
])
def test_known_packets(packet, expected):
    assert packet.hex(' ') == expected


def test_checksum_matches_the_definition():
    for body in (bytes([1, 2, 1]),
                 bytes([0xFE, 0x0A, 0x83, 0x28, 1, 1, 1, 2, 1]),
                 bytes([5, 4, 0, 0xFF, 0xFF])):
        assert P.checksum(body) == (~sum(body)) & 0xFF


def test_parse_status_roundtrip_and_fields():
    pkt = P.build_packet(3, 0, bytes([0x00, 0x08, 0x10, 0x00, 0x02, 0x00]))
    assert P.parse_status(pkt, expect_id=3) == (3, 0, bytes([0x00, 0x08, 0x10, 0x00, 0x02, 0x00]))
    assert P.parse_status(bytes.fromhex('ff ff 01 02 00 fc')) == (1, 0, b'')   # ping への応答（エラーなし）
    assert P.parse_status(bytes.fromhex('ff ff 01 02 20 dc'))[1] == P.ERR_OVERLOAD


@pytest.mark.parametrize('data, why', [
    (bytes.fromhex('ff ff 01 02 00 fb'), 'checksum'),             # チェックサム誤り
    (bytes.fromhex('ff ff 01 03 00 fc'), 'length'),               # LEN と実長が合わない
    (bytes.fromhex('ff ff 01 02 00 fc 00'), 'length'),            # 余分なバイト
    (bytes.fromhex('ff fe 01 02 00 fc'), 'header'),
    (bytes.fromhex('ff ff 01 02'), 'short'),
    (b'', 'short'),
])
def test_parse_status_rejects_bad_packets(data, why):
    with pytest.raises(P.ProtocolError, match=why):
        P.parse_status(data)


def test_parse_status_rejects_wrong_id():
    with pytest.raises(P.ProtocolError, match='unexpected id'):
        P.parse_status(P.build_packet(2, 0), expect_id=1)


def test_sync_write_rejects_wrong_data_length():
    with pytest.raises(ValueError):
        P.sync_write(42, 2, [(1, b'\x00')])


@pytest.mark.parametrize('value', [0, 1, 100, 2047, 4095, -1, -100, -2047])
def test_signed_roundtrip(value):
    assert P.decode_signed(P.encode_signed(value)) == value


def test_sign_bit_encoding():
    assert P.encode_signed(-5) == 0x8005 and P.decode_signed(0x8005) == -5


def test_u16_little_endian():
    assert P.u16(0x0800) == b'\x00\x08' and P.from_u16(b'\x34\x12') == 0x1234


# --- M-2: 書き込み系は broadcast と範囲外の ID を拒否する -----------------------

@pytest.mark.parametrize('bad_id', [0, P.BROADCAST_ID, P.MAX_ID + 1])
def test_write_rejects_ids_outside_the_single_servo_range(bad_id):
    with pytest.raises(ValueError):
        P.write(bad_id, 40, b'\x01')


def test_sync_write_rejects_a_broadcast_item_id():
    with pytest.raises(ValueError):
        P.sync_write(40, 1, [(1, b'\x01'), (P.BROADCAST_ID, b'\x01')])


# --- M-3: encode_signed は範囲外を黙って折り返さない ----------------------------

def test_encode_signed_rejects_values_that_do_not_fit():
    for bad in (32768, -32768, 40000):
        with pytest.raises(ValueError):
            P.encode_signed(bad)
    with pytest.raises(ValueError):
        P.encode_signed(1024, bit=10)
    assert P.encode_signed(32767) == 32767 and P.encode_signed(-32767) == 0xFFFF
    assert P.decode_signed(P.encode_signed(-32767)) == -32767


# --- 1 パケットの引数は上限（250 バイト）を超えて送らない ---------------------

def test_build_packet_rejects_too_many_params():
    with pytest.raises(ValueError):
        P.build_packet(1, P.INST_WRITE, bytes(251))
    packet = P.build_packet(1, P.INST_WRITE, bytes(250))   # 上限ちょうどは送れる
    assert P.parse_instruction(packet)[2] == bytes(250)


def test_write_rejects_an_oversized_payload():
    with pytest.raises(ValueError):
        P.write(1, 40, bytes(250))   # アドレス 1 バイトを足すと上限を超える


def test_sync_write_rejects_an_oversized_packet():
    with pytest.raises(ValueError):
        P.sync_write(42, 7, [(i, bytes(7)) for i in range(1, 40)])   # 引数は 2 + 39 * 8 = 314 バイト


# --- 応答としてはありえない ID・ERR を parse_status で弾く（エコーの取り違え対策）---

def test_parse_status_rejects_the_broadcast_id():
    with pytest.raises(P.ProtocolError, match='status id'):
        P.parse_status(P.build_packet(P.BROADCAST_ID, 0))   # broadcast は応答を返さない


def test_parse_status_rejects_ids_above_the_addressable_range():
    with pytest.raises(P.ProtocolError, match='status id'):
        P.parse_status(P.build_packet(P.MAX_ID + 1, 0))


def test_parse_status_rejects_error_bytes_with_the_top_bit_set():
    with pytest.raises(P.ProtocolError, match='error byte'):
        P.parse_status(P.build_packet(1, P.INST_SYNC_READ))   # 0x82 は指令バイトであってエラーバイトではない


def test_parse_instruction_still_accepts_broadcast_packets():
    # 指令側は broadcast 宛てと最上位ビットの立つ指令バイトが正規の形なので、応答側の範囲検証は入れない
    sid, inst, _ = P.parse_instruction(P.sync_read(56, 6, [1, 2]))
    assert (sid, inst) == (P.BROADCAST_ID, P.INST_SYNC_READ)
    sid, inst, _ = P.parse_instruction(P.sync_write(40, 1, [(1, b'\x01')]))
    assert (sid, inst) == (P.BROADCAST_ID, P.INST_SYNC_WRITE)
