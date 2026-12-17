"""実機用の transport（pyserial）。serial はここで初めて import する（試験・mock では要らない）。"""
import time


class SerialTransport:

    def __init__(self, port, baudrate=1000000):
        import serial   # 遅延 import
        # exclusive: バスは 1 プロセスだけが使う。他と取り合うと指令が混ざるので、開くときに占有する
        self._ser = serial.Serial(port=port, baudrate=baudrate, timeout=0,
                                  write_timeout=0.1, exclusive=True)

    def write(self, data):
        if self._ser.write(data) != len(data):
            raise OSError('incomplete serial write')
        self._ser.flush()

    def read(self, n, timeout):
        deadline = time.monotonic() + timeout
        buf = b''
        while len(buf) < n:
            chunk = self._ser.read(n - len(buf))
            if chunk:
                buf += chunk
            elif time.monotonic() >= deadline:
                break
            else:
                time.sleep(0.0002)
        return buf

    def reset_input_buffer(self):
        self._ser.reset_input_buffer()

    def close(self):
        self._ser.close()
