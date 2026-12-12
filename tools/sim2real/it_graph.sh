#!/usr/bin/env bash
# R-01 / R-04(両 distro で同じ) : mode 間の公開グラフを採って比べる。
source "$(dirname "$0")/lib.sh"
make_calibration
G="$OUT/graphs"; mkdir -p "$G"

# --- SO-101 -----------------------------------------------------------------------------------------
# 共通の入口（check:=start）
for mode in mock; do
  timeout 90 ros2 launch sim2real_bringup bringup.launch.py robot:=so101 mode:=$mode check:=start graph_out:="$G/so101_${mode}_entry.json" >"$OUT/launch_so101_${mode}_entry.log" 2>&1
  echo "so101 $mode entry exit=$?"
done
# 単独起動
bg "$OUT/standalone_mock.log" ros2 launch so101_hardware so101.launch.py mode:=mock
sleep 3; probe "$G/so101_mock_standalone.json"; stop_pid "$LAST"; sleep 2
# real（pty の擬似バス、transport=serial の本物のコード）
start_pty
timeout 90 ros2 launch sim2real_bringup bringup.launch.py robot:=so101 mode:=real real_enable:=true max_velocity_rad_s:=2.0 port:="$PTY_PATH" \
  calibration_file:="$CAL_TRUE" check:=start graph_out:="$G/so101_real_entry.json" >"$OUT/launch_so101_real_entry.log" 2>&1
echo "so101 real entry exit=$?"
bg "$OUT/standalone_real.log" ros2 launch so101_hardware so101.launch.py mode:=real real_enable:=true max_velocity_rad_s:=2.0 port:="$PTY_PATH" calibration_file:="$CAL_TRUE"
sleep 3; probe "$G/so101_real_standalone.json"; stop_pid "$LAST"; sleep 2
cleanup_all
# sim（fake Unity + Endpoint）
start_endpoint; start_fake
timeout 90 ros2 launch sim2real_bringup bringup.launch.py robot:=so101 mode:=sim check:=start graph_out:="$G/so101_sim_entry.json" >"$OUT/launch_so101_sim_entry.log" 2>&1
echo "so101 sim entry exit=$?"
bg "$OUT/standalone_sim.log" ros2 launch so101_hardware so101.launch.py mode:=sim
sleep 3; probe "$G/so101_sim_standalone.json"; stop_pid "$LAST"; sleep 2
cleanup_all

ls "$G"
for f in so101_mock_entry so101_mock_standalone so101_real_entry so101_real_standalone so101_sim_entry so101_sim_standalone; do
  [ -s "$G/$f.json" ] || result R-01 "so101 $f" FAIL "graph not captured (see $f logs)"
done
g() { [ -s "$G/$1.json" ]; }
if g so101_mock_entry && g so101_sim_entry;  then graph_equal R-01 "so101 mock-vs-sim"  "$G/so101_mock_entry.json" mock "$G/so101_sim_entry.json" sim; fi
if g so101_mock_entry && g so101_real_entry; then graph_equal R-01 "so101 mock-vs-real" "$G/so101_mock_entry.json" mock "$G/so101_real_entry.json" real; fi
for m in mock real sim; do
  if g so101_${m}_entry && g so101_${m}_standalone; then
    graph_equal R-01 "so101 $m entry-vs-standalone" "$G/so101_${m}_entry.json" $m "$G/so101_${m}_standalone.json" $m
  fi
done

# --- 2 輪車両・倒立二輪（mock のみ。sim は Unity アセットが F2 以降、real は実機のプロトコルが未確定）------------
for robot in diffdrive pendulum; do
  timeout 90 ros2 launch sim2real_bringup bringup.launch.py robot:=$robot mode:=mock check:=start graph_out:="$G/${robot}_mock_entry.json" >"$OUT/launch_${robot}_mock_entry.log" 2>&1
  bg "$OUT/standalone_${robot}.log" ros2 launch sim2real_drivers $robot.launch.py mode:=mock
  sleep 3; probe "$G/${robot}_mock_standalone.json"; stop_pid "$LAST"; sleep 2
  if g ${robot}_mock_entry && g ${robot}_mock_standalone; then
    graph_equal R-01 "$robot mock entry-vs-standalone" "$G/${robot}_mock_entry.json" mock "$G/${robot}_mock_standalone.json" mock
  else
    result R-01 "$robot mock entry-vs-standalone" FAIL "graph not captured"
  fi
  timeout 60 ros2 launch sim2real_bringup bringup.launch.py robot:=$robot mode:=real real_enable:=true >"$OUT/launch_${robot}_real.log" 2>&1
  rc=$?
  result R-06b "$robot real refused" "$([ $rc -ne 0 ] && echo PASS || echo FAIL)" "launch exit=$rc (real transport undefined, config check first)"
  result R-01 "$robot sim/real graph" NOT-RUN "sim: Unity asset is F2 or later; real: protocol undecided (OQ-05..07 / real OS)"
done

# --- publisher の history depth（discovery では観測できないので静的に確かめる）---------------------------------
python3 - "$(ros2 pkg prefix so101_hardware)" <<'PY'
import ast, sys, glob, os
from sim2real_drivers.nodes import PUBLIC_QOS
bad = []
srcs = glob.glob(os.path.join(sys.argv[1], 'lib', 'python3*', 'site-packages', 'so101_hardware', 'node.py'))
for path in srcs:
    for n in ast.walk(ast.parse(open(path).read())):
        if isinstance(n, ast.Call) and getattr(n.func, 'attr', '') == 'create_publisher':
            depth = n.args[2] if len(n.args) > 2 else None
            if not (isinstance(depth, ast.Constant) and depth.value == 10):
                bad.append((path, ast.dump(depth) if depth else None))
ok = bool(srcs) and not bad and PUBLIC_QOS.depth == 10 and PUBLIC_QOS.reliability.name == 'RELIABLE'
print('RESULT R-01 | publisher depth (static) | %s | so101_hardware node.py create_publisher depth=10, sim2real_drivers PUBLIC_QOS depth=%d %s (discovery does not carry depth)'
      % ('PASS' if ok else 'FAIL', PUBLIC_QOS.depth, bad))
PY
