"""実機用 transport（pyserial）の単体テスト。serial モジュールごと差し替えるので、実ポートは開かない。"""
import sys
import types

import pytest

from so101_hardware.serial_transport import SerialTransport


class FakeSerial:
    """pyserial の Serial の代わり。開かれたときの引数と、読み書きの記録を持つ。"""

    instances = []

    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.written = []
        self.flushed = 0
        self.reset_count = 0
        self.closed = False
        self.incoming = bytearray()
        FakeSerial.instances.append(self)

    def write(self, data):
        self.written.append(bytes(data))
        return len(data)

    def flush(self):
        self.flushed += 1

    def read(self, n):
        out = bytes(self.incoming[:n])
        del self.incoming[:n]
        return out

    def reset_input_buffer(self):
        self.reset_count += 1
        self.incoming.clear()

    def close(self):
        self.closed = True


@pytest.fixture
def fake_serial(monkeypatch):
    FakeSerial.instances = []
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=FakeSerial))
    return FakeSerial


def test_opens_the_port_exclusively(fake_serial):
    SerialTransport('/dev/ttyFAKE0')
    (ser,) = fake_serial.instances
    assert ser.kwargs['port'] == '/dev/ttyFAKE0'
    assert ser.kwargs['baudrate'] == 1000000   # 既定のボーレート
    assert ser.kwargs['exclusive'] is True     # 他のプロセスとポートを取り合わない
    assert ser.kwargs['timeout'] == 0 and ser.kwargs['write_timeout'] == 0.1


def test_write_forwards_the_bytes_and_flushes(fake_serial):
    transport = SerialTransport('/dev/ttyFAKE0', baudrate=115200)
    (ser,) = fake_serial.instances
    assert ser.kwargs['baudrate'] == 115200
    transport.write(b'\xff\xff\x01')
    assert ser.written == [b'\xff\xff\x01'] and ser.flushed == 1


def test_read_collects_until_the_requested_length(fake_serial):
    transport = SerialTransport('/dev/ttyFAKE0')
    (ser,) = fake_serial.instances
    ser.incoming.extend(b'\xff\xff\x01\x02')
    assert transport.read(4, 0.05) == b'\xff\xff\x01\x02'
    assert transport.read(4, 0.01) == b''   # 来なければ timeout まで待って短く返す


def test_reset_input_buffer_delegates(fake_serial):
    transport = SerialTransport('/dev/ttyFAKE0')
    (ser,) = fake_serial.instances
    transport.reset_input_buffer()
    assert ser.reset_count == 1


def test_close_closes_the_port_without_sending_anything(fake_serial):
    # トルクを切るのはバス／ドライバ側の責務で、transport の close はポートを閉じるだけにする。
    # 閉じる拍子に何か送ると、終わりかけのバスへ余計な指令が流れてしまう
    transport = SerialTransport('/dev/ttyFAKE0')
    (ser,) = fake_serial.instances
    transport.close()
    assert ser.closed is True and ser.written == []


def test_short_write_is_an_io_failure(fake_serial):
    transport = SerialTransport('/dev/ttyFAKE0')
    fake_serial.instances[0].write = lambda data: len(data) - 1
    with pytest.raises(OSError, match='incomplete'):
        transport.write(b'abc')
