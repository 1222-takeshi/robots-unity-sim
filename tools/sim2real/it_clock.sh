#!/usr/bin/env bash
# R-05: 時刻源が mode で決まる。上書きの拒否、既知の /clock 列の注入、clock_guard の終了コード。
source "$(dirname "$0")/lib.sh"
make_calibration
L="ros2 launch sim2real_bringup bringup.launch.py"

# --- launch 引数の上書き（check:=launch は何も起動しない）-------------------------------------------------
refuse() {   # refuse <label> <args...> : 終了コード != 0 を期待
  local label="$1"; shift
  timeout 60 $L "$@" check:=launch >"$OUT/clock_refuse.log" 2>&1; local rc=$?
  result R-05 "override refused: $label" "$([ $rc -ne 0 ] && echo PASS || echo FAIL)" "exit=$rc"
}
accept() {
  local label="$1"; shift
  timeout 60 $L "$@" check:=launch >"$OUT/clock_accept.log" 2>&1; local rc=$?
  result R-05 "allowed: $label" "$([ $rc -eq 0 ] && echo PASS || echo FAIL)" "exit=$rc"
}
refuse "so101 mock use_sim_time:=true" robot:=so101 mode:=mock use_sim_time:=true
refuse "so101 real use_sim_time:=true" robot:=so101 mode:=real real_enable:=true use_sim_time:=true
refuse "diffdrive mock use_sim_time:=true" robot:=diffdrive mode:=mock use_sim_time:=true
refuse "pendulum mock use_sim_time:=true" robot:=pendulum mode:=mock use_sim_time:=true
refuse "so101 replay use_sim_time:=false" robot:=so101 mode:=replay use_sim_time:=false
accept "so101 sim use_sim_time:=true" robot:=so101 mode:=sim use_sim_time:=true
accept "so101 sim default (false)" robot:=so101 mode:=sim
accept "so101 mock default" robot:=so101 mode:=mock

# --- sim: 既知の /clock 列を注入し、/joint_states の stamp が /clock 由来 ---------------------------------
start_endpoint; start_fake --clock
bg "$OUT/clock_sim_launch.log" $L robot:=so101 mode:=sim use_sim_time:=true
sleep 4
rsp="$(ros2 param get /robot_state_publisher use_sim_time 2>&1)"
result R-05 "sim robot_state_publisher use_sim_time" "$(echo "$rsp" | grep -q True && echo PASS || echo FAIL)" "$rsp"
if python3 "$TOOLS/check_clock.py" --expect sim --samples 100 >"$OUT/check_clock_sim.log" 2>&1; then
  result R-05 "sim stamps from /clock (0 of 100 mismatched)" PASS "$(tail -1 "$OUT/check_clock_sim.log")"
else
  result R-05 "sim stamps from /clock" FAIL "$(tail -1 "$OUT/check_clock_sim.log")"
fi
cleanup_all; sleep 1

# --- mock: /clock を注入しても stamp は壁時計、use_sim_time は false -------------------------------------
bg "$OUT/clock_mock_launch.log" $L robot:=so101 mode:=mock
sleep 4
bg "$OUT/inject.log" python3 "$TOOLS/inject_clock.py"
if python3 "$TOOLS/check_clock.py" --expect wall --samples 100 >"$OUT/check_clock_mock.log" 2>&1; then
  result R-05 "mock ignores injected /clock" PASS "$(tail -1 "$OUT/check_clock_mock.log")"
else
  result R-05 "mock ignores injected /clock" FAIL "$(tail -1 "$OUT/check_clock_mock.log")"
fi
rsp="$(ros2 param get /robot_state_publisher use_sim_time 2>&1)"
result R-05 "mock use_sim_time false" "$(echo "$rsp" | grep -q False && echo PASS || echo FAIL)" "$rsp"
cleanup_all; sleep 1

# --- clock_guard の終了コード ---------------------------------------------------------------------------
guard() {   # guard <label> <expected rc> <fake args...>
  local label="$1" want="$2"; shift 2
  start_endpoint
  [ $# -gt 0 ] && start_fake "$@"
  rm -f "$OUT/marker.json"
  timeout 40 ros2 run sim2real_bringup clock_guard --ros-args -p marker_file:="$OUT/marker.json" >"$OUT/guard.log" 2>&1; local rc=$?
  result R-05 "clock_guard $label" "$([ $rc -eq $want ] && echo PASS || echo FAIL)" "exit=$rc (want $want) marker=$(cat "$OUT/marker.json" 2>/dev/null)"
  cleanup_all; sleep 1
}
guard "no /clock for 5 s -> 3" 3
guard "clock stops 6 s -> 3" 3 --clock --clock-stall-at 2 --clock-stall-for 8
guard "clock goes backward -> 4 (INVALID)" 4 --clock --clock-backward-at 2
# 4 s の停止→再開は継続（20 s 動かして、まだ生きていること = timeout の 124）
start_endpoint; start_fake --clock --clock-stall-at 2 --clock-stall-for 4
timeout 18 ros2 run sim2real_bringup clock_guard >"$OUT/guard.log" 2>&1; rc=$?
result R-05 "clock stops 4 s then resumes: continues" "$([ $rc -eq 124 ] && echo PASS || echo FAIL)" "exit=$rc (124 = still running when stopped)"
cleanup_all
