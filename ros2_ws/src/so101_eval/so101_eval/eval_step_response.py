"""SO-101 のステップ応答を測るノード。

目標の列（so101_joint_commander と同じ YAML）を /joint_commands に送りながら /joint_states を記録し、
終わったら指標と合否を出力先に書く。

  ros2 run so101_eval eval_step_response --ros-args \
      -p sequence_file:=$(ros2 pkg prefix --share so101_joint_commander)/config/targets_steps.yaml
判定の項目は、シーケンスの criteria_profile（hold / step / pose / limits）で決まる。

出力（output_dir/<run_id>/）:
  run.json     期待するステップ数、可動範囲（途中で終わった記録を見つけるため）、実行環境（ホスト名、開始・終了の loadavg）、
               タイマーの周期と間隔の最大、基準の上書き
  steps.csv    ステップごと・関節ごとの指令（時刻、直前の目標、目標、送った値、ステップ中のタイマー間隔の最大 tick_max_s）
  samples.csv  /joint_states の記録（受信時刻、stamp、関節、position、velocity）
  metrics.csv  指標と合否（analyze.py）
  verdict.json, summary.txt  全体の合否（受信間隔の最大と p99、タイマー間隔の最大を含む）
終了コード: PASS 0、FAIL 1、引数・ファイルの誤り 2、状態が来ない・時計が進まない 3、INVALID（ノード自身が止まった）4。
カバー率の基準は、シーケンスの YAML の criteria:（例 criteria: {coverage_max_gap_s: 0.2}）か、同名のノードのパラメータで変えられる
（パラメータが優先。未指定は -1。変えられるのは metrics.OVERRIDABLE_CRITERIA だけ）。
時刻は、このノードの時計で測った受信時刻（指令と状態で同じ時計を使う）。
/joint_states の header.stamp は記録だけして、判定には使わない。
"""
import csv
import datetime
import json
import os
import socket
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import yaml

from so101_eval import analyze, metrics, plan
from so101_joint_commander import joints


def default_sequence():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('so101_joint_commander'), 'config', 'targets_steps.yaml')
    except Exception:
        return ''


class StepResponseEval(Node):

    def __init__(self):
        super().__init__('so101_eval_step_response')
        self.declare_parameter('sequence_file', default_sequence())
        self.declare_parameter('commands_topic', '/joint_commands')
        self.declare_parameter('states_topic', '/joint_states')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('output_dir', '/eval')
        self.declare_parameter('run_id', '')
        self.declare_parameter('wait_for_states_s', 10.0)
        self.declare_parameter('wait_for_clock_s', 10.0)
        for key in metrics.OVERRIDABLE_CRITERIA:   # 未指定は -1（シーケンスの criteria: か、既定値を使う）
            self.declare_parameter(key, -1.0)
        self.declare_parameter('urdf_path', joints.default_urdf_path())

        p = self.get_parameter
        with open(p('sequence_file').value, 'r') as f:
            data = yaml.safe_load(f)
        self.steps = joints.load_sequence(data)
        self.criteria_overrides = metrics.overrides_from_sequence(data)
        self.criteria_overrides.update(metrics.parse_overrides(
            {k: p(k).value for k in metrics.OVERRIDABLE_CRITERIA if p(k).value != -1.0}))
        too_short = metrics.validate_sequence_windows(self.steps, self.criteria_overrides)
        if too_short:
            raise ValueError('sequence cannot be judged: ' + '; '.join(too_short))
        self.limits, warnings = joints.resolve_limits(p('urdf_path').value)
        for w in warnings:
            self.get_logger().warn(w)
        run_id = p('run_id').value or 'so101_step_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.run_dir = os.path.join(p('output_dir').value, run_id)
        os.makedirs(self.run_dir, exist_ok=False)
        self.wait_for_states_s = float(p('wait_for_states_s').value)
        self.clock_watch = joints.ClockStartWatch(float(p('wait_for_clock_s').value))
        self.period = 1.0 / float(p('rate_hz').value)
        self.tick_last = None           # ノード自身のタイマーの間隔（ノードの時計）。止まったかどうかの判定に使う
        self.tick_max = {}              # ステップ番号 → そのステップの間隔の最大
        self.hostname = socket.gethostname()
        self.loadavg_start = self._loadavg()

        self.samples = []
        self.step_rows = []
        self.last_target = None
        self.t0 = None
        self.index = -1
        self.step_start = None
        self.step_target = None
        self.step_sent = None
        self.step_msg = None
        self.done = False
        self.failed_to_start = False
        self.started_wait = self.get_clock().now()
        self.wait_started_wall = time.monotonic()  # 状態を待つ時間は壁時計で測る（/clock が来なくても切れる）

        self.pub = self.create_publisher(JointState, p('commands_topic').value, 10)
        self.create_subscription(JointState, p('states_topic').value, self._on_state, 50)
        self.create_timer(self.period, self._tick)
        self.get_logger().info(f'{len(self.steps)} steps; output -> {self.run_dir}')

    @staticmethod
    def _loadavg():
        try:
            return [round(v, 2) for v in os.getloadavg()]
        except OSError:
            return None

    def _now_s(self):
        return (self.get_clock().now() - self.started_wait).nanoseconds * 1e-9

    def _on_state(self, msg):
        t = self._now_s()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_target is None:
            # 最初の状態を、最初のステップの「直前の目標」にする
            # NaN/inf を含む状態は採らない（採ると、指定しない関節の期待値が NaN のまま残る）
            self.last_target = metrics.initial_state(msg.name, msg.position, self.limits)
        if self.index < 0 or self.done:
            return
        for i, n in enumerate(msg.name):
            if n not in self.limits or i >= len(msg.position):
                continue
            vel = msg.velocity[i] if i < len(msg.velocity) else float('nan')
            self.samples.append((t, stamp, n, msg.position[i], vel))

    def _begin_step(self, now_s):
        self._close_step(now_s)
        self.index += 1
        if self.index >= len(self.steps):
            self.done = True
            return
        step = self.steps[self.index]
        expected, sent, names, positions = plan.plan_step(self.last_target, step, self.limits)
        self.step_start = now_s
        self.step_prev = dict(self.last_target)
        self.step_target = expected
        self.step_sent = sent
        self.step_msg = (names, positions)
        self.get_logger().info(f"step {self.index} '{step['name']}' ({step['hold_s']:.1f} s)")

    def _close_step(self, now_s):
        if self.index < 0 or self.index >= len(self.steps):
            return
        step = self.steps[self.index]
        for n in joints.JOINT_NAMES:
            self.step_rows.append({
                'step': self.index, 'name': step['name'], 'profile': step['profile'], 't_cmd': f'{self.step_start:.6f}', 't_end': f'{now_s:.6f}',
                'joint': n, 'start': repr(self.step_prev[n]), 'target': repr(self.step_target[n]),
                'sent': repr(self.step_sent[n]), 'raw': step['raw'],
                'tick_max_s': f"{self.tick_max.get(self.index, 0.0):.6f}",
            })
        self.last_target = dict(self.step_target)

    def _tick(self):
        if self.done:
            return
        now_s = self._now_s()
        if self.tick_last is not None and self.index >= 0:
            # 前の tick からの間隔を、それまで続いていたステップのものとして残す
            self.tick_max[self.index] = max(self.tick_max.get(self.index, 0.0), now_s - self.tick_last)
        self.tick_last = now_s
        if self.index < 0:
            if self.last_target is None:
                return
            self._begin_step(now_s)
        elif now_s - self.step_start >= self.steps[self.index]['hold_s']:
            self._begin_step(now_s)
            if self.done:
                return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = (list(v) for v in self.step_msg)
        self.pub.publish(msg)

    def check_wait_timeout(self):
        """最初の /joint_states を待つ時間が切れたら、開始できなかったことにする（メインループから呼ぶ）。"""
        if self.index < 0 and self.last_target is None and not self.done \
                and time.monotonic() - self.wait_started_wall > self.wait_for_states_s:
            self.get_logger().error(f'no complete /joint_states within {self.wait_for_states_s:.0f} s')
            self.failed_to_start = True
            self.done = True

    def check_clock(self):
        """ノードの時計が一度も進まないまま wait_for_clock_s（壁時計）が過ぎたら、開始できなかったことにする。

        use_sim_time:=true で /clock が来ないと、時計が止まったままでタイマーが動かず、何も起きないように見える。
        """
        if self.done:
            return
        if self.clock_watch.update(self.get_clock().now().nanoseconds, time.monotonic()):
            self.get_logger().error(
                f'the node clock has not advanced for {self.clock_watch.timeout_s:.0f} s; '
                'with use_sim_time:=true, /clock must be published (otherwise use use_sim_time:=false)')
            self.failed_to_start = True
            self.done = True

    def write_records(self):
        with open(os.path.join(self.run_dir, 'run.json'), 'w') as f:
            json.dump({'expected_steps': len(self.steps), 'limits': self.limits,
                       'profiles': sorted({s['profile'] for s in self.steps}),
                       'timer_period_s': self.period,
                       'tick_max_s': max(self.tick_max.values()) if self.tick_max else None,
                       'criteria_overrides': self.criteria_overrides,
                       'host': {'hostname': self.hostname, 'loadavg_start': self.loadavg_start,
                                'loadavg_end': self._loadavg()}}, f, indent=2)
        with open(os.path.join(self.run_dir, 'steps.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=analyze.STEP_FIELDS)
            w.writeheader()
            w.writerows(self.step_rows)
        with open(os.path.join(self.run_dir, 'samples.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(analyze.SAMPLE_FIELDS)
            for t, stamp, n, pos, vel in self.samples:
                w.writerow([f'{t:.6f}', f'{stamp:.9f}', n, repr(pos), repr(vel)])


def main(args=None):
    rclpy.init(args=args)
    node = None
    rc = 1
    try:
        node = StepResponseEval()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.check_wait_timeout()
            node.check_clock()
        node.write_records()
        if node.failed_to_start:
            rc = 3
        else:
            lines, summary = analyze.analyze_dir(node.run_dir)
            for line in lines:
                node.get_logger().info(line)
            rc = analyze.exit_code(summary)
    except (ValueError, OSError, yaml.YAMLError) as e:
        print(f'so101_eval: {e}', file=sys.stderr)
        rc = 2
    except KeyboardInterrupt:
        if node is not None:
            node.write_records()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
