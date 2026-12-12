"""SO-101 の目標角を /joint_commands（sensor_msgs/msg/JointState, rad）に送るノード。

使い方（どちらか）:
  # 1 つの目標を duration_s 秒、rate_hz で送り続ける（取りこぼし対策で繰り返し送る）
  ros2 run so101_joint_commander send_joint_targets --ros-args \
      -p joint_names:="[shoulder_pan, elbow_flex]" -p positions:="[0.5, -0.3]" -p duration_s:=3.0
  # 目標の列（YAML）を順に送る
  ros2 run so101_joint_commander send_joint_targets --ros-args \
      -p targets_file:=$(ros2 pkg prefix --share so101_joint_commander)/config/targets_poses.yaml

目標は URDF の可動範囲に制限してから送り、制限したら警告を出す（YAML で raw: true の目標は制限しない）。
"""
import sys
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import JointState
import yaml

from so101_joint_commander import joints


class JointTargetSender(Node):

    def __init__(self):
        super().__init__('so101_joint_commander')
        self.declare_parameter('topic', '/joint_commands')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('targets_file', '')
        self.declare_parameter('loop', False)
        self.declare_parameter('joint_names', [''])
        self.declare_parameter('positions', [0.0], ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('duration_s', 2.0)
        self.declare_parameter('clamp', True)
        self.declare_parameter('urdf_path', joints.default_urdf_path())
        self.declare_parameter('wait_for_clock_s', 10.0)

        p = self.get_parameter
        self.rate_hz = float(p('rate_hz').value)
        if not self.rate_hz > 0:
            raise ValueError('rate_hz must be > 0')
        self.loop = bool(p('loop').value)
        self.do_clamp = bool(p('clamp').value)
        self.limits, warnings = joints.resolve_limits(p('urdf_path').value)
        for w in warnings:
            self.get_logger().warn(w)

        targets_file = p('targets_file').value
        if targets_file:
            with open(targets_file, 'r') as f:
                self.steps = joints.load_sequence(yaml.safe_load(f))
            self.get_logger().info(f'{len(self.steps)} steps from {targets_file}')
        else:
            names = [n for n in p('joint_names').value if n]
            positions = list(p('positions').value)
            if not names:
                names = list(joints.JOINT_NAMES)
            target = joints.normalize_target(positions, names)
            self.steps = [{'name': 'single', 'positions': target,
                           'hold_s': float(p('duration_s').value), 'raw': False,
                           'raw_names': False, 'keep_order': False, 'profile': 'step'}]

        self.pub = self.create_publisher(JointState, p('topic').value, 10)
        self.index = 0
        self.step_start = None
        self.done = False
        self.clock_watch = joints.ClockStartWatch(float(p('wait_for_clock_s').value))
        self.clock_stalled = False
        self.create_timer(1.0 / self.rate_hz, self._tick)

    def check_clock(self):
        """ノードの時計が一度も進まないまま wait_for_clock_s（壁時計）が過ぎたら、終わりにする。

        use_sim_time:=true で /clock が来ないと、タイマーが動かず何も送られない。
        """
        if self.done:
            return
        if self.clock_watch.update(self.get_clock().now().nanoseconds, time.monotonic()):
            self.get_logger().error(
                f'the node clock has not advanced for {self.clock_watch.timeout_s:.0f} s; '
                'with use_sim_time:=true, /clock must be published (otherwise use use_sim_time:=false)')
            self.clock_stalled = True
            self.done = True

    def _tick(self):
        if self.done:
            return
        now = self.get_clock().now()
        step = self.steps[self.index]
        if self.step_start is None:
            self.step_start = now
            self.get_logger().info(f"step {self.index} '{step['name']}': {step['positions']} for {step['hold_s']:.2f} s")
        target = step['positions']
        if self.do_clamp and not step['raw']:
            target, clamped = joints.clamp_target(target, self.limits)
            if clamped and now == self.step_start:
                self.get_logger().warn(f'clamped to joint limits: {", ".join(clamped)}')
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name, msg.position = joints.ordered(target, step['keep_order'])
        self.pub.publish(msg)

        if (now - self.step_start).nanoseconds * 1e-9 >= step['hold_s']:
            self.index += 1
            self.step_start = None
            if self.index >= len(self.steps):
                if self.loop:
                    self.index = 0
                else:
                    self.done = True
                    self.get_logger().info('sequence finished')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = JointTargetSender()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.check_clock()
        if node is not None and node.clock_stalled:
            return 3
    except (ValueError, OSError, yaml.YAMLError) as e:
        print(f'so101_joint_commander: {e}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
