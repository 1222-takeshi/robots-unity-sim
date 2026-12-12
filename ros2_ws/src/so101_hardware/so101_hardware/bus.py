"""サーボバスの抽象（ROS にも通信方式にも依存しない）。ドライバはこの 5 つだけを使う。"""
from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class ServoReading:
    position: int   # ticks（符号付き。0〜4095 が通常の範囲で、0 の少し下は負で返る）
    speed: int      # ticks/s（符号付き）
    load: int       # 生の値（符号付き。単位はデータシート依存）
    error: int = 0  # 応答のエラーバイト（0 は異常なし。ビットの意味は protocol.ERR_*、名前は protocol.error_names）


class ServoBus(ABC):

    @abstractmethod
    def ping(self, servo_id):
        """応答があれば True、なければ False。"""

    @abstractmethod
    def read_states(self, ids):
        """{id: ServoReading}。応答しなかったサーボは含めない。"""

    @abstractmethod
    def write_goals(self, goals):
        """goals = {id: ticks}。応答は待たない。"""

    @abstractmethod
    def set_torque(self, ids, enabled):
        """ids のトルクを入れる／切る。"""

    @abstractmethod
    def close(self):
        pass
