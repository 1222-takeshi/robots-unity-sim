"""ros2 run sim_common_bringup sim_reset [--timeout 2] [--attempts 5] [--wait 30] [--seq N]

成功すると結果を JSON 1 行で出して 0、応答がなければ 2、Unity 側が見えなければ 3。
sim 時刻で動かすときは `--ros-args -p use_sim_time:=true`。
"""
import argparse
import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from sim_common_bringup.sim_reset import SimResetClient, SimResetTimeout


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog='sim_reset', description='Call /sim/reset once.')
    p.add_argument('--timeout', type=float, default=2.0, help='seconds to wait per attempt (wall clock)')
    p.add_argument('--attempts', type=int, default=5, help='max number of sends (same seq)')
    p.add_argument('--wait', type=float, default=30.0,
                   help='seconds to wait for the simulator to appear (0 = do not wait)')
    p.add_argument('--seq', type=int, default=None, help='first seq (default: random)')
    return p


def main(argv=None) -> int:
    """argv は program 名を含む（既定は sys.argv）。"""
    argv = list(sys.argv if argv is None else argv)
    args = _parser().parse_args(remove_ros_args(args=argv)[1:])
    rclpy.init(args=argv)
    try:
        node = Node('sim_reset_cli')
        client = SimResetClient(node, timeout_s=args.timeout, max_attempts=args.attempts, first_seq=args.seq)
        if args.wait > 0 and not client.wait_for_sim(args.wait):
            print(json.dumps({'ok': False, 'error': 'simulator not found'}))
            return 3
        try:
            r = client.reset()
        except SimResetTimeout as e:
            print(json.dumps({'ok': False, 'error': str(e)}))
            return 2
        print(json.dumps({'ok': True, 'seq': r.seq, 'stamp_sec': r.stamp.sec, 'stamp_nanosec': r.stamp.nanosec,
                          'attempts': r.attempts, 'elapsed_s': round(r.elapsed_s, 3)}))
        return 0
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
