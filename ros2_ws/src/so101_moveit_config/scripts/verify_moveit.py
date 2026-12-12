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
"""
import sys
import time

import rclpy
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from moveit_msgs.srv import GetMotionPlan
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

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


class Verifier(Node):

    def __init__(self):
        super().__init__('so101_moveit_verifier')
        self.states = {}
        self.create_subscription(JointState, '/joint_states', self._on_states, 10)
        self.plan_cli = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.exec_cli = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')

    def _on_states(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.states[n] = float(p)

    def wait_ready(self):
        self.get_logger().info('waiting for /joint_states, plan service, execute action...')
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if (len(self.states) >= 6 and self.plan_cli.service_is_ready()
                    and self.exec_cli.server_is_ready()):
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
        future = self.plan_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if not future.done() or future.result() is None:
            return None, 'plan service timeout'
        res = future.result().motion_plan_response
        if res.error_code.val != 1:  # SUCCESS
            return None, f'plan failed: error_code={res.error_code.val}'
        return res.trajectory.joint_trajectory, ''

    def execute(self, joint_trajectory):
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

    def settle_error(self, target):
        """落ち着くまで待ち、目標との最大誤差 [rad] を返す。"""
        deadline = time.monotonic() + SETTLE_TIMEOUT_S
        last_err = None
        stable_since = None
        while time.monotonic() < deadline:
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


def main():
    rclpy.init()
    node = Verifier()
    ok_all = True
    try:
        if not node.wait_ready():
            print('VERIFY_RESULT FAIL: move_group / driver not ready', flush=True)
            return 1
        for label, group, target in TARGETS:
            traj, err = node.plan(group, target)
            if traj is None:
                print(f'{label} group={group} PLAN FAIL: {err}', flush=True)
                ok_all = False
                continue
            vmax = max_velocity(traj)
            ok_exec, exec_msg = node.execute(traj)
            if not ok_exec:
                print(f'{label} group={group} PLAN OK points={len(traj.points)} '
                      f'max_vel={vmax:.3f} EXEC FAIL: {exec_msg}', flush=True)
                ok_all = False
                continue
            err_final = node.settle_error(target)
            ok = err_final <= ERROR_LIMIT_RAD and vmax <= VELOCITY_LIMIT_RAD_S
            ok_all = ok_all and ok
            print(f'{label} group={group} PLAN OK points={len(traj.points)} '
                  f'max_vel={vmax:.3f} rad/s EXEC OK '
                  f'final_err={err_final:.4f} rad '
                  f'-> {"OK" if ok else "NG"}', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(f'VERIFY_RESULT {"PASS" if ok_all else "FAIL"}', flush=True)
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
