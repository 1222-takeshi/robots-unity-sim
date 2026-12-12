#!/usr/bin/env bash
# R-08 (b): DDS 経由の再生（ros2 bag play --clock 100）。完走、/reference/* と出力が別トピック、件数が 99〜101%。
# 先頭の取りこぼし対策: player は --start-paused で止めた状態で起動し（下記の shim）、
# count_topics が購読のマッチング完了を確認してから再開する（--gate-replay）。
# /clock 逆行で clock_guard が打ち切った回は、件数で FAIL にせず INVALID と記録する（R-05 の定義どおり）。
source "$(dirname "$0")/lib.sh"
W="$OUT/replay_$$"; mkdir -p "$W"
L="ros2 launch sim2real_bringup bringup.launch.py"

# ros2 bag play のときだけ --start-paused を足す shim。実物の ros2 は絶対パスで呼び、
# 他の引数はそのまま通す。replay の launch（bringup.launch.py が ExecuteProcess で
# ros2 bag play を起動する）にだけ PATH の先頭として効かせる。
SHIM="$W/shim"; mkdir -p "$SHIM"
REAL_ROS2="$(command -v ros2)"
if [ -n "$REAL_ROS2" ]; then
  cat > "$SHIM/ros2" <<EOF2
#!/usr/bin/env bash
if [ "\${1:-}" = "bag" ] && [ "\${2:-}" = "play" ]; then
  shift 2
  exec "$REAL_ROS2" bag play --start-paused "\$@"
fi
exec "$REAL_ROS2" "\$@"
EOF2
  chmod +x "$SHIM/ros2"
fi

run_robot() {   # run_robot <robot> <command topic>... -- <output topic>...
  local robot="$1"; shift
  local cmds=() outs=()
  while [ "$1" != "--" ]; do cmds+=("$1"); shift; done; shift
  outs=("$@")
  python3 "$TOOLS/make_bag.py" "$robot" "$W/$robot" >/dev/null
  local refs=(); for c in "${cmds[@]}"; do refs+=("/reference$c"); done
  python3 "$TOOLS/count_topics.py" "${refs[@]}" "${outs[@]}" "${cmds[@]}" --idle 3 --bag "$W/$robot" --gate-replay --out "$W/$robot.counts.json" >/dev/null 2>&1 &
  local cpid=$!
  sleep 3
  if [ -n "$REAL_ROS2" ]; then
    PATH="$SHIM:$PATH" timeout 90 $L robot:=$robot mode:=replay bag:="$W/$robot" topics:="$(IFS=,; echo "${cmds[*]},${outs[*]}")" clock_marker:="$W/$robot.clock.json" >"$W/$robot.launch.log" 2>&1
  else
    timeout 90 $L robot:=$robot mode:=replay bag:="$W/$robot" topics:="$(IFS=,; echo "${cmds[*]},${outs[*]}")" clock_marker:="$W/$robot.clock.json" >"$W/$robot.launch.log" 2>&1
  fi
  local rc=$?
  wait $cpid
  python3 - "$robot" "$rc" "$W/$robot" "$W/$robot.counts.json" "$W/$robot.clock.json" "${cmds[*]}" "|" "${outs[*]}" <<'PY'
import json, os, sys
from sim2real_bringup import bag_io
robot, rc, bag, counts_path, marker_path = sys.argv[1:6]
rest = sys.argv[6:]
i = rest.index('|')
cmds = rest[0].split(); outs = rest[i + 1].split()
counts = json.load(open(counts_path))
marker = json.load(open(marker_path)) if os.path.exists(marker_path) else {}
top = bag_io.bag_topics(bag)
ok, notes = int(rc) == 0, [f'exit={rc}']
for t in cmds:
    ref, same = counts.get('/reference' + t, 0), counts.get(t, 0)
    r = ref / top[t][1]
    ok &= 0.99 <= r <= 1.01 and same == 0
    notes.append(f'{t}: /reference={ref}/{top[t][1]} on-original={same}')
for t in outs:
    r = counts.get(t, 0) / top[t][1]
    ok &= 0.99 <= r <= 1.01
    notes.append(f'{t}: {counts.get(t, 0)}/{top[t][1]}')
verdict = 'PASS' if ok else 'FAIL'
if marker.get('status') == 'INVALID':
    # clock_guard が /clock 逆行で launch ごと止めた回。記録側の事象で判定できない（R-05）
    verdict = 'INVALID'
    notes.insert(0, 'clock_guard aborted the run: %s' % marker.get('reason', ''))
print('RESULT R-08b | replay %s | %s | %s' % (robot, verdict, '; '.join(notes)))
PY
}

run_robot so101 /joint_commands -- /joint_states
run_robot diffdrive /cmd_vel -- /odom
run_robot pendulum /left_wheel_effort_controller/commands /right_wheel_effort_controller/commands -- /imu

# bag に無いトピックを要求したら終了コード != 0
timeout 60 $L robot:=diffdrive mode:=replay bag:="$W/diffdrive" topics:=/cmd_vel,/not_in_bag >"$W/missing.log" 2>&1; rc=$?
result R-08b "replay missing topic refused" "$([ $rc -ne 0 ] && echo PASS || echo FAIL)" "exit=$rc"
timeout 60 $L robot:=diffdrive mode:=replay bag:="$W/nonexistent" >"$W/nobag.log" 2>&1; rc=$?
result R-08b "replay without bag refused" "$([ $rc -ne 0 ] && echo PASS || echo FAIL)" "exit=$rc"
