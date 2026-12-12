"""エコー付きアダプタ（送った指令がそのまま受信側にも現れる半二重の変換器）越しの bus。

指令パケットと応答パケットは形が同じで、ping 指令はエラーバイトの位置が 0x01（電圧エラー）
として読める。エコーを応答と取り違えると、存在しない ID にも「応答あり」と誤判定する
（エコーのあるアダプタで ping が誤って True になる）。
ここでは mock の手前にエコーを差し込む transport で、その再現と対策を確認する。
"""
from so101_hardware import protocol as P
from so101_hardware.mock import MockTransport
from so101_hardware.sts3215 import STS3215Bus

from helpers import FakeClock, IDS, make_bus


class EchoTransport:
    """書いたバイト列が、サーボの応答より先に受信側へそのまま現れる transport。"""

    def __init__(self, inner):
        self.inner = inner
        self._echo = bytearray()

    def write(self, data):
        self._echo.extend(data)
        self.inner.write(data)

    def read(self, n, timeout):
        out = bytes(self._echo[:n])
        del self._echo[:n]
        if len(out) < n:
            out += self.inner.read(n - len(out), timeout)
        return out

    def reset_input_buffer(self):
        self._echo.clear()
        self.inner.reset_input_buffer()

    def close(self):
        self.inner.close()


def make_echo_bus(**mock_kwargs):
    clock = FakeClock()
    mock = MockTransport(ids=IDS, clock=clock, sleep=clock.sleep, **mock_kwargs)
    bus = STS3215Bus(EchoTransport(mock), clock=clock, goal_speed=0, goal_acc=0)
    return bus, mock, clock


def test_ping_does_not_mistake_the_echo_for_a_reply():
    bus, _, _ = make_echo_bus(missing_ids=(2,))
    assert bus.ping(2) is False   # 返ってくるのはエコーだけで、サーボはいない
    assert bus.ping(1) is True    # エコーの後ろに本物の応答が来る


def test_ping_without_an_echo_adapter_is_unchanged():
    bus, _, _ = make_bus(missing_ids=(2,))
    assert bus.ping(2) is False
    assert bus.ping(1) is True


def test_ping_true_when_the_reply_is_byte_identical_to_the_echo():
    # ERR がちょうど指令バイト (0x01) と一致すると、応答はエコーとバイト列まで同じになる。
    # エコーと本物の応答が 1 つずつ並ぶので、エコーを 1 つ取り除けば応答が残る。
    bus, mock, _ = make_echo_bus()
    mock.errors[1] = P.ERR_VOLTAGE
    assert bus.ping(1) is True


def test_write_register_returns_the_servos_error_byte_not_the_echo():
    bus, mock, _ = make_echo_bus()
    assert bus.write_register(1, P.REG_TORQUE_ENABLE, b'\x01') == 0   # エコーだと指令バイト 0x03 が返る
    assert mock.torque(1) == 1


def test_read_states_over_an_echo_adapter():
    bus, _, _ = make_echo_bus()
    found = bus.read_states(IDS)
    assert sorted(found) == IDS   # broadcast 指令のエコーは応答として数えない
