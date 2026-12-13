#!/usr/bin/env python3
"""SO-101 MoveIt 検証スクリプト（docs/so101/moveit_verification.md の基準で判定）。

前提: ドライバ（mode:=mock）と moveit.launch.py が起動していること。

やること:
  1. 固定した目標姿勢（T1..T5 はアーム、G1 はグリッパ）ごとに
     MoveIt の計画サービス（/plan_kinematic_path）を呼ぶ  -> C2
  2. 計画した軌道を /execute_trajectory で実行する（受け口経由でドライバへ）
  3. 落ち着いた時点の /joint_states と目標の誤差を測る    -> C3
  4. 軌道の点列から最大速度を求める                        -> C5

出力は1目標1行＋最後に VERIFY_RESULT PASS/FAIL。終了コードも同じ意味。
隔離モックでは --stop-contract と --result-wait-s で受け口へ直接実行できる。
"""
import argparse
import math
import signal
import sys
import time
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from moveit_msgs.srv import GetMotionPlan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from unique_identifier_msgs.msg import UUID

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
              'wrist_flex', 'wrist_roll']

TARGETS = [
    ('T1', 'arm', dict(zip(ARM_JOINTS, [0.0, 0.0, 0.0, 0.0, 0.0]))),
    ('T2', 'arm', dict(zip(ARM_JOINTS, [0.6, -0.5, 0.9, -0.4, 0.8]))),
    ('T3', 'arm', dict(zip(ARM_JOINTS, [-0.8, 0.4, -1.0, 0.6, -1.2]))),
    ('T4', 'arm', dict(zip(ARM_JOINTS, [1.2, -1.0, 1.3, -0.9, 1.8]))),
    ('T5', 'arm', dict(zip(ARM_JOINTS, [-1.4, 0.9, 0.5, 1.2, -2.0]))),
    ('G1', 'gripper', {'gripper': 1.0}),
]

ERROR_LIMIT_RAD = 0.02      # C3
VELOCITY_LIMIT_RAD_S = 2.0  # C5（ドライバのソフト上限）
SETTLE_TIMEOUT_S = 15.0
STOP_POLL_S = 0.05
CONTROLLER_JOINTS = {'arm': set(ARM_JOINTS), 'gripper': {'gripper'}}
TERMINAL_STATUS = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


class TimedResponse:
    def __init__(self, future):
        self.future = future
        self.completed_at = None
        if future.done():
            self.completed_at = time.monotonic()
            return

        set_result = future.set_result
        set_exception = future.set_exception

        def timestamp(complete):
            def finish(value):
                self.completed_at = time.monotonic()
                future.set_result = set_result
                future.set_exception = set_exception
                complete(value)
            return finish

        # The single-threaded verifier installs these before spinning. Jazzy
        # can schedule a done callback later than the response completion.
        future.set_result = timestamp(set_result)
        future.set_exception = timestamp(set_exception)


class Verifier(Node):

    def __init__(self, result_wait_s=None, stopped=lambda: False):
        super().__init__('so101_moveit_verifier')
        self.result_wait_s = result_wait_s
        self.stopped = stopped
        self.end_sequence = False
        self.states = {}
        self.create_subscription(JointState, '/joint_states', self._on_states, 10)
        self.plan_cli = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        if result_wait_s is None:
            self.exec_cli = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
            self.execution_clients = [self.exec_cli]
        else:
            self.direct_clients = {
                group: ActionClient(self, FollowJointTrajectory,
                                    f'/{group}_controller/follow_joint_trajectory')
                for group in CONTROLLER_JOINTS
            }
            self.execution_clients = self.direct_clients.values()

    def _on_states(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.states[n] = float(p)

    def wait_ready(self):
        self.get_logger().info('waiting for /joint_states, plan service, execute action...')
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline and not self.stopped():
            rclpy.spin_once(self, timeout_sec=0.2)
            if (len(self.states) >= 6 and self.plan_cli.service_is_ready()
                    and all(cli.server_is_ready() for cli in self.execution_clients)):
                return True
        return False

    def plan(self, group, target):
        req = GetMotionPlan.Request()
        mpr = MotionPlanRequest()
        mpr.group_name = group
        mpr.pipeline_id = 'ompl'
        mpr.num_planning_attempts = 3
        mpr.allowed_planning_time = 5.0
        mpr.max_velocity_scaling_factor = 1.0
        mpr.max_acceleration_scaling_factor = 1.0
        mpr.start_state.is_diff = True
        cons = Constraints()
        for name, pos in target.items():
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            cons.joint_constraints.append(jc)
        mpr.goal_constraints.append(cons)
        req.motion_plan_request = mpr
        if self.result_wait_s is None:
            future = self.plan_cli.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
            if not future.done() or future.result() is None:
                return None, 'plan service timeout'
            response = future.result()
        else:
            if self.stopped():
                return None, 'stop requested before planning'
            deadline = self._deadline()
            response = self._wait_for(self._submit(self.plan_cli.call_async, req), deadline)
            if response is None:
                return None, self._unknown()
        res = response.motion_plan_response
        if res.error_code.val != 1:  # SUCCESS
            return None, f'plan failed: error_code={res.error_code.val}'
        trajectory = res.trajectory.joint_trajectory
        if self.result_wait_s is not None:
            names = trajectory.joint_names
            multi = res.trajectory.multi_dof_joint_trajectory
            if (not names or not trajectory.points or len(names) != len(set(names))
                    or not set(names) <= CONTROLLER_JOINTS[group]
                    or any(len(point.positions) != len(names) for point in trajectory.points)
                    or multi.joint_names or multi.points):
                return None, 'unsupported joint trajectory for ' + group
        return trajectory, ''

    def execute(self, joint_trajectory, group=None):
        if self.result_wait_s is not None:
            return self._execute_direct(joint_trajectory, group)
        goal = ExecuteTrajectory.Goal()
        goal.trajectory.joint_trajectory = joint_trajectory
        send_future = self.exec_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return False, 'execute goal rejected'
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=120.0)
        if not result_future.done():
            return False, 'execute timeout'
        code = result_future.result().result.error_code.val
        return code == 1, f'execute error_code={code}'

    def _deadline(self):
        deadline = time.monotonic() + self.result_wait_s
        if not math.isfinite(deadline):
            raise ValueError('--result-wait-s must form a finite monotonic deadline')
        return deadline

    def _request(self, send, *args, **kwargs):
        try:
            return send(*args, **kwargs)
        except Exception as exc:
            self.get_logger().warning(f'{send.__name__} failed: {exc}')
            return None

    def _submit(self, send, *args, **kwargs):
        future = self._request(send, *args, **kwargs)
        return TimedResponse(future) if future is not None else None

    def _read_before(self, pending, deadline):
        if pending.completed_at < deadline:
            return self._request(pending.future.result)
        return None

    def _wait_for(self, pending, deadline):
        while True:
            if pending is not None and pending.future.done():
                response = self._read_before(pending, deadline)
                if response is not None:
                    return response
                pending = None
            if time.monotonic() >= deadline:
                return None
            self._spin_to(deadline)

    def _spin_to(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining > 0:
            rclpy.spin_once(self, timeout_sec=min(STOP_POLL_S, remaining))

    def _unknown(self):
        self.end_sequence = True
        return 'result unknown'

    def _execute_direct(self, trajectory, group):
        goal = FollowJointTrajectory.Goal(trajectory=trajectory)
        goal_id = UUID(uuid=list(uuid4().bytes))
        send = self.direct_clients[group].send_goal_async
        if self.stopped():
            return False, 'stop requested before execution'
        deadline = self._deadline()
        handle = self._wait_for(self._submit(send, goal, goal_uuid=goal_id), deadline)
        if handle is None:
            return False, self._unknown()
        if not handle.accepted:
            return False, 'execute goal rejected'

        result = self._submit(handle.get_result_async)
        cancel_sent = False
        cancel = None
        goal_uuid = bytes(handle.goal_id.uuid)

        while True:
            if cancel is not None and cancel.future.done():
                self._report_cancel(self._read_before(cancel, deadline), goal_uuid)
                cancel = None
            if result is not None and result.future.done():
                response = self._read_before(result, deadline)
                result = None
                if response is not None and response.status in TERMINAL_STATUS:
                    status = TERMINAL_STATUS[response.status]
                    code = response.result.error_code
                    self.get_logger().info(
                        f'execution goal={goal_uuid.hex()} status={status} error_code={code}')
                    self.end_sequence = response.status == GoalStatus.STATUS_CANCELED
                    if cancel is not None:
                        self._report_cancel(self._wait_for(cancel, deadline), goal_uuid)
                    success = (response.status == GoalStatus.STATUS_SUCCEEDED
                               and code == FollowJointTrajectory.Result.SUCCESSFUL)
                    return success, status
            # A timely acceptance can be read just after the deadline. Send
            # a pending stop for the owned goal even when no wait time remains.
            if self.stopped() and not cancel_sent:
                cancel_sent = True
                cancel = self._submit(handle.cancel_goal_async)
            if time.monotonic() >= deadline:
                return False, self._unknown()
            self._spin_to(deadline)

    def _report_cancel(self, response, goal_uuid):
        if response is not None:
            matched = any(bytes(goal.goal_id.uuid) == goal_uuid
                          for goal in response.goals_canceling)
            self.get_logger().info(f'cancel goal={goal_uuid.hex()} acknowledged={matched}')

    def settle_error(self, target):
        """落ち着くまで待ち、目標との最大誤差 [rad] を返す。"""
        deadline = time.monotonic() + SETTLE_TIMEOUT_S
        last_err = None
        stable_since = None
        while time.monotonic() < deadline and not self.stopped():
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(n in self.states for n in target):
                err = max(abs(self.states[n] - p) for n, p in target.items())
                last_err = err
                if err <= ERROR_LIMIT_RAD:
                    if stable_since is None:
                        stable_since = time.monotonic()
                    elif time.monotonic() - stable_since >= 0.5:
                        return err
                else:
                    stable_since = None
        return last_err if last_err is not None else float('inf')


def max_velocity(joint_trajectory):
    """軌道の点列の velocities があればそれを、無ければ差分で最大速度を求める。"""
    pts = joint_trajectory.points
    vmax = 0.0
    for pt in pts:
        for v in pt.velocities:
            vmax = max(vmax, abs(v))
    if vmax > 0.0:
        return vmax
    for p0, p1 in zip(pts, pts[1:]):
        dt = ((p1.time_from_start.sec - p0.time_from_start.sec)
              + (p1.time_from_start.nanosec - p0.time_from_start.nanosec) * 1e-9)
        if dt <= 0:
            continue
        for a, b in zip(p0.positions, p1.positions):
            vmax = max(vmax, abs(b - a) / dt)
    return vmax


def run(node):
    ok_all = True
    if not node.wait_ready():
        print('VERIFY_RESULT FAIL: move_group / driver not ready', flush=True)
        return None
    for label, group, target in TARGETS:
        if node.stopped():
            ok_all = False
            break
        traj, err = node.plan(group, target)
        if traj is None:
            print(f'{label} group={group} PLAN FAIL: {err}', flush=True)
            ok_all = False
            if node.end_sequence:
                break
            continue
        vmax = max_velocity(traj)
        ok_exec, exec_msg = node.execute(traj, group)
        if not ok_exec:
            print(f'{label} group={group} PLAN OK points={len(traj.points)} '
                  f'max_vel={vmax:.3f} EXEC FAIL: {exec_msg}', flush=True)
            ok_all = False
            if node.end_sequence:
                break
            continue
        if node.stopped():
            ok_all = False
            break
        err_final = node.settle_error(target)
        ok = err_final <= ERROR_LIMIT_RAD and vmax <= VELOCITY_LIMIT_RAD_S
        ok_all = ok_all and ok
        print(f'{label} group={group} PLAN OK points={len(traj.points)} '
              f'max_vel={vmax:.3f} rad/s EXEC OK '
              f'final_err={err_final:.4f} rad '
              f'-> {"OK" if ok else "NG"}', flush=True)
    ok_all = ok_all and not node.stopped()
    return 0 if ok_all else 1


def parse_args(argv):
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('--stop-contract', action='store_true')
    parser.add_argument('--result-wait-s', type=float)
    args, ros_args = parser.parse_known_args(argv)
    bound = args.result_wait_s
    if args.stop_contract:
        if bound is None or not math.isfinite(bound) or bound <= 0:
            parser.error('--stop-contract requires a finite positive --result-wait-s')
    elif bound is not None:
        parser.error('--result-wait-s requires --stop-contract')
    return args, ros_args


def main():
    args, ros_args = parse_args(sys.argv[1:])
    stop = False

    def request_stop(_signum, _frame):
        nonlocal stop
        stop = True

    previous = None
    if args.stop_contract:
        previous = signal.signal(signal.SIGINT, request_stop)
    try:
        rclpy.init(args=[sys.argv[0], *ros_args],
                   signal_handler_options=SignalHandlerOptions.NO if args.stop_contract else None)
        try:
            node = Verifier(args.result_wait_s, lambda: stop)
            try:
                status = run(node)
            finally:
                node.destroy_node()
        finally:
            rclpy.shutdown()
    finally:
        if previous is not None:
            signal.signal(signal.SIGINT, previous)
    if status is None:
        return 1
    print(f'VERIFY_RESULT {"PASS" if status == 0 else "FAIL"}', flush=True)
    return status


if __name__ == '__main__':
    sys.exit(main())
