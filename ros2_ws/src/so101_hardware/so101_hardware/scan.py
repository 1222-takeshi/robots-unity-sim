"""バス上のサーボを探す／ID を付け替える（セットアップ用。1 台ずつつないで使う）。

  ros2 run so101_hardware so101_scan --port /dev/ttyACM0                 ID 1〜10 に ping
  ros2 run so101_hardware so101_scan --port /dev/ttyACM0 --set-id 1 3
      ID 1 のサーボを ID 3 に変える（バスにはそのサーボ 1 台だけ）
  ros2 run so101_hardware so101_scan --mock                              mock で動作確認（実機は開かない）
"""
import argparse
import sys

from so101_hardware.mock import MockTransport
from so101_hardware.sts3215 import STS3215Bus


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baudrate', type=int, default=1000000)
    ap.add_argument('--max-id', type=int, default=10)
    ap.add_argument('--set-id', nargs=2, type=int, metavar=('OLD', 'NEW'))
    ap.add_argument('--mock', action='store_true')
    a = ap.parse_args(argv)
    if a.mock:
        bus = STS3215Bus(MockTransport())
    else:
        from so101_hardware.serial_transport import SerialTransport
        bus = STS3215Bus(SerialTransport(a.port, a.baudrate))
    try:
        if a.set_id:
            old, new = a.set_id
            ok = bus.set_id(old, new)
            print(f'id {old} -> {new}: ' + ('ok' if ok else 'no reply from the new id'))
            return 0 if ok else 1
        found = [i for i in range(1, a.max_id + 1) if bus.ping(i)]
        print('found: ' + (', '.join(map(str, found)) if found else 'none'))
        return 0 if found else 1
    finally:
        bus.close()


if __name__ == '__main__':
    sys.exit(main())
