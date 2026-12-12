#!/usr/bin/env bash
# it_*.sh が使う共通の関数。コンテナの中で、ws を source したあとに読み込む。
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"
OUT="${OUT:-/out}"
TOOLS=/repo/tools/sim2real
[ -d "$TOOLS" ] || TOOLS=/ws/tools/sim2real
ALLOW="$(ros2 pkg prefix sim2real_bringup)/share/sim2real_bringup/config/modes_allowlist.yaml"
CAL_TRUE="$OUT/calibration_true.yaml"
PIDS=()

result() { echo "RESULT $1 | $2 | $3 | $4"; }   # RESULT <id> | <対象> | PASS/FAIL/NOT-RUN | <根拠>

make_calibration() {
  sed 's/^calibrated: false/calibrated: true/' "$(ros2 pkg prefix so101_hardware)/share/so101_hardware/config/calibration_template.yaml" > "$CAL_TRUE"
}

start_endpoint() {
  # compose.yaml の既定と同じ SingleThreadedExecutor（mt だと Humble で欠落・遅延が出る: docker/compose.yaml のコメント）
  ENDPOINT_EXECUTOR="${ENDPOINT_EXECUTOR:-st}" setsid python3 /usr/local/bin/sim-endpoint-exec.py --ros-args -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=10001 >"$OUT/endpoint.log" 2>&1 &
  EP_PID=$!; PIDS+=("$EP_PID"); sleep 2
}

start_fake() {   # 引数は fake_unity_so101.py にそのまま渡す
  python3 "$TOOLS/fake_unity_so101.py" --port 10001 "$@" >"$OUT/fake_unity.log" 2>&1 &
  FAKE_PID=$!; PIDS+=("$FAKE_PID")
}

start_pty() {
  python3 "$TOOLS/pty_servo.py" >"$OUT/pty_path.txt" 2>"$OUT/pty.err" &
  PTY_PID=$!; PIDS+=("$PTY_PID"); sleep 1.5
  PTY_PATH="$(head -1 "$OUT/pty_path.txt")"
}

bg() {   # bg <log> cmd... : 新しいセッションで起動し、PID をグローバル LAST に入れる
  local log="$1"; shift
  setsid "$@" >"$log" 2>&1 &
  LAST=$!; PIDS+=("$LAST")
}

stop_pid() { kill -INT -- "-$1" 2>/dev/null || kill -INT "$1" 2>/dev/null || true; sleep 1; kill -KILL -- "-$1" 2>/dev/null || true; }

cleanup_all() { for p in "${PIDS[@]}"; do stop_pid "$p"; done; PIDS=(); }
trap cleanup_all EXIT

# 公開グラフを採る（独立起動用）。graph_probe を別プロセスで走らせる。
probe() { ros2 run sim2real_bringup graph_probe --ros-args -p out:="$1" -p settle_s:="${2:-6.0}" -p use_sim_time:=false >>"$OUT/probe.log" 2>&1; }

graph_equal() {   # graph_equal <id> <label> <A.json> <modeA> <B.json> <modeB>
  local id="$1" label="$2"; shift 2
  if ros2 run sim2real_bringup graph_diff "$1" "$2" "$3" "$4" --allowlist "$ALLOW" >"$OUT/diff_${label//[ \/]/_}.txt" 2>&1; then
    result "$id" "$label" PASS "公開グラフの差が空 ($(python3 -c "import json;g=json.load(open('$1'));print(len(g['topics']),'topics')"))"
  else
    result "$id" "$label" FAIL "$(grep -m3 DIFF "$OUT/diff_${label//[ \/]/_}.txt" | tr '\n' ' ')"
  fi
}
