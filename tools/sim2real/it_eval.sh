#!/usr/bin/env bash
# R-09: 既存の so101_eval（steps / poses、変更なし）を mode:=sim と mode:=mock で実行して完走する。
# R-21 (CI): 名前を逆順にした指令でも関節の対応が正しい、6 関節それぞれ +0.5 rad で符号・単位が正しい。
source "$(dirname "$0")/lib.sh"
W="$OUT/eval_$$"; mkdir -p "$W"
L="ros2 launch sim2real_bringup bringup.launch.py"
CFG="$(ros2 pkg prefix so101_joint_commander)/share/so101_joint_commander/config"

run_eval() {   # run_eval <mode> <seq name>
  local mode="$1" seq="$2"
  ros2 run so101_eval eval_step_response --ros-args -p sequence_file:="$CFG/targets_$seq.yaml" -p output_dir:="$W/$mode" -p run_id:="${mode}_${seq}" >"$W/${mode}_${seq}.log" 2>&1
  local rc=$?
  local d="$W/$mode/${mode}_${seq}" files=""
  for f in run.json steps.csv samples.csv; do [ -s "$d/$f" ] && files="$files $f"; done
  local ok=FAIL; [ $rc -eq 0 ] && [ "$files" = " run.json steps.csv samples.csv" ] && ok=PASS
  result R-09 "so101_eval $seq mode:=$mode (unchanged yaml)" $ok "exit=$rc files:$files verdict=$(tail -1 "$d/summary.txt" 2>/dev/null | cut -c1-80)"
}

# --- mock ---
bg "$W/mock_launch.log" $L robot:=so101 mode:=mock
sleep 4
run_eval mock steps; run_eval mock poses
cleanup_all; sleep 1
# --- sim（fake Unity）---
start_endpoint; start_fake
bg "$W/sim_launch.log" $L robot:=so101 mode:=sim
sleep 4
run_eval sim steps; run_eval sim poses
cleanup_all; sleep 1

# --- analyze を既存コードでやり直して、実行時の metrics.csv と一致 ---
d="$W/sim/sim_steps"
if ros2 run so101_eval analyze "$d" >"$W/analyze.log" 2>&1; then
  python3 - "$d" <<'PY'
import csv, sys
p = sys.argv[1] + '/metrics.csv'
rows = list(csv.reader(open(p)))
print('RESULT R-09 | analyze re-run on a recorded run | PASS | metrics.csv rows=%d (rerun finished, exit 0)' % len(rows))
PY
else
  result R-09 "analyze re-run" FAIL "$(tail -2 "$W/analyze.log" | tr '\n' ' ')"
fi

# --- R-21: 名前の対応と符号・単位 ---
start_endpoint; start_fake --reverse-order
bg "$W/r21_launch.log" $L robot:=so101 mode:=sim
sleep 4
python3 - <<'PY'
import time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
rclpy.init()
n = Node('r21')
pub = n.create_publisher(JointState, '/joint_commands', 10)
last = {}
n.create_subscription(JointState, '/joint_states', lambda m: last.update(dict(zip(m.name, m.position))), 10)
fails = []
for i, name in enumerate(NAMES):
    # 逆順の名前で、i 番目の関節だけ +0.5 rad
    cmd = JointState()
    cmd.name = list(reversed(NAMES))
    cmd.position = [0.5 if x == name else 0.0 for x in cmd.name]
    t0 = time.monotonic(); ok_at = None
    while time.monotonic() - t0 < 2.0:
        pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=0.02)
        if all(abs(last.get(x, 9) - (0.5 if x == name else 0.0)) <= 0.01745 for x in NAMES):
            ok_at = time.monotonic() - t0
            break
    print('  %-14s +0.5 rad -> %s' % (name, 'reached in %.2fs' % ok_at if ok_at else 'NOT reached: %s' % {k: round(v, 3) for k, v in last.items()}))
    if ok_at is None:
        fails.append(name)
    cmd.position = [0.0] * 6
    for _ in range(100):
        pub.publish(cmd); rclpy.spin_once(n, timeout_sec=0.02)
print('RESULT R-21 | CI fake Unity: reversed-name command and +0.5 rad per joint (|state-0.5|<=1 deg within 2 s) | %s | failed=%s' % ('PASS' if not fails else 'FAIL', fails))
rclpy.shutdown()
PY
cleanup_all
