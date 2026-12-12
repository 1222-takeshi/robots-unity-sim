#!/usr/bin/env bash
# 手順 1-6: Docker 側を作って Unity なしで検証する（Unity のインストール中に並行して実行できる）
#   docker compose build / up -d → healthy 待ち → AC-F2-1/2/4/5/7 → 擬似 Unity クライアントで AC-F1-1/2/3 相当（ROS 側だけ）
#   → コンテナから Mac:9000 への到達確認（15_pico_port_check.sh）→ 最後に Endpoint を再起動（FR-F1-9）
# 結果: eval/<run_id>/10_docker.summary.txt
SCRIPT_TAG=10_docker; source "$(dirname "$0")/lib.sh"
log "variant=$F1_VARIANT compose: $COMPOSE_FILES"
t0=$(date +%s)
dc build 2>&1 | tee "$EVAL/10_docker_build.log" | tail -5
result build "$( [ ${PIPESTATUS[0]} -eq 0 ] && echo PASS || echo FAIL)" "docker compose build ($(( $(date +%s) - t0 ))s)"
dc up -d 2>&1 | tee -a "$EVAL/10_docker.log"

# AC-F2-1: healthy 待ち（最大 120 秒）
for d in humble jazzy; do
  st=""; for i in $(seq 1 60); do st=$(docker inspect -f '{{.State.Health.Status}}' rus-ros-$d 2>/dev/null); [ "$st" = healthy ] && break; sleep 2; done
  result AC-F2-1 "$( [ "$st" = healthy ] && echo PASS || echo FAIL)" "ros-$d health=$st"
done
# AC-F2-2: arm64
for d in humble jazzy; do
  img=$(docker inspect -f '{{.Config.Image}}' rus-ros-$d); arch=$(docker image inspect "$img" --format '{{.Architecture}}')
  result AC-F2-2 "$( [ "$arch" = arm64 ] && echo PASS || echo FAIL)" "$img arch=$arch endpoint=$(rx $d 'cat /opt/ros_tcp_ws/ENDPOINT_VERSION' | tr -d '\r')"
done
# AC-F2-4: ポート（Endpoint へは接続してすぐ切るだけ。最後に再起動するので Unity には影響しない）
for p in 10000 10001 8765 8766; do
  nc -z -G 3 localhost $p >/dev/null 2>&1 && result AC-F2-4 PASS "localhost:$p" || result AC-F2-4 FAIL "localhost:$p"
done
# AC-F2-5: distro 間の隔離
rx humble "timeout 6 ros2 topic pub -r 2 /iso_test std_msgs/msg/String '{data: iso}' >/dev/null 2>&1 &
           sleep 5; ros2 topic list | grep -c /iso_test" > "$EVAL/iso_humble.txt" 2>&1 &
sleep 3; jz=$(rx jazzy "ros2 topic list --no-daemon" | grep -c /iso_test); wait
result AC-F2-5 "$( [ "$jz" = 0 ] && [ "$(tr -d '\r' < "$EVAL/iso_humble.txt" | tail -1)" -ge 1 ] && echo PASS || echo FAIL)" "humble sees /iso_test=$(tr -d '\r' < "$EVAL/iso_humble.txt" | tail -1), jazzy sees=$jz"
# AC-F2-7: eval のマウント
for d in humble jazzy; do
  rx $d "cd /eval/$F1_RUN_ID && timeout 6 ros2 bag record -o bag_test_\$(hostname) /rosout >/dev/null 2>&1; ls -d bag_test_\$(hostname)" >/dev/null 2>&1
  [ -d "$EVAL/bag_test_ros-$d" ] && result AC-F2-7 PASS "eval/$F1_RUN_ID/bag_test_ros-$d" || result AC-F2-7 FAIL "bag not found for ros-$d"
done
git -C "$REPO" status --porcelain eval/ | grep -v -E 'eval/(\.gitkeep|README\.md)' | head -3 > "$EVAL/git_status_eval.txt"
result AC-F2-7git "$( [ -s "$EVAL/git_status_eval.txt" ] && echo FAIL || echo PASS)" "git status --porcelain eval/ が空であること"

# F2 追加（2輪車両 DQ-13/17）: ros-jazzy の追加パッケージと diff-drive-robot の ws マウント
pk=$(rx jazzy 'which check_urdf >/dev/null && python3 -c "import serial, yaml" && ros2 pkg prefix joint_state_publisher >/dev/null && ros2 pkg prefix tf2_tools >/dev/null && echo ok' 2>/dev/null | tr -d '\r')
result F2-ddr-pkgs "$( [ "$pk" = ok ] && echo PASS || echo FAIL)" "check_urdf, python3-serial/yaml, joint_state_publisher, tf2_tools"
if [ "$DDR_MOUNT" = 1 ]; then
  n=$(rx jazzy 'ls /ddr_ws/src | wc -l' 2>/dev/null | tr -d '\r ')
  result F2-ddr-ws "$( [ "${n:-0}" -ge 1 ] && echo PASS || echo FAIL)" "DDR_WS=$DDR_WS -> /ddr_ws/src（$n 項目）"
else
  result F2-ddr-ws SKIP "DDR_WS=$DDR_WS がないのでマウントしていない"
fi

# 擬似 Unity クライアント（Mac から Docker の公開ポートへ。python3 がなければコンテナ内から localhost へ = ポート公開は通らない）
fake() { # fake <distro> <args...>
  local d=$1; shift; local p; p=$(port_of $d)
  if have_host_python; then /usr/bin/python3 "$REPO/tools/fake_unity_client.py" --port "$p" "$@"
  else dc exec -T ros-$d python3 /robots-unity-sim/tools/fake_unity_client.py --port "$p" "$@"; fi
}
for d in humble jazzy; do
  dc restart ros-$d >/dev/null; sleep 6   # 試験ごとに Endpoint を再起動（FR-F1-9）
  fake $d --duration 25 --require-cmd-vel > "$EVAL/fake_$d.log" 2>&1 &
  FP=$!; sleep 4
  got=""; for i in 1 2 3; do got=$(rx $d "timeout 8 ros2 topic echo /unity_ping --once" 2>/dev/null | grep data); [ -n "$got" ] && break; done
  result F1pre-1 "$( [ -n "$got" ] && echo PASS || echo FAIL)" "$d: $got"
  rx $d "timeout 14 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.5}}' >/dev/null 2>&1"
  wait $FP
  cv=$(grep '=== CMD_VEL' "$EVAL/fake_$d.log"); sm=$(grep '=== SUMMARY' "$EVAL/fake_$d.log")
  w=$(echo "$cv" | sed -n 's/.*max_in_any_10s_window=\([0-9]*\).*/\1/p')
  result F1pre-2 "$( [ "${w:-0}" -ge 95 ] && echo PASS || echo FAIL)" "$d: $cv | $sm"
  # RTT（上流 Connector と同じ書き方 split、と TCP_NODELAY あり）。relay はコンテナ内で起動
  for mode in "--write-mode split" "--write-mode split --nodelay"; do
    dc restart ros-$d >/dev/null; sleep 6
    dc exec -d ros-$d ros-env ros2 run topic_tools relay /f1/rtt_ping /f1/rtt_pong
    sleep 3
    tag=$(echo "$mode" | tr -d ' -')
    fake $d $mode --rtt-seconds 30 --rtt-warmup 3 --rtt-json "$EVAL/fake_rtt_${d}_${tag}.json" > "$EVAL/fake_rtt_${d}_${tag}.log" 2>&1
    result F1pre-3 INFO "$d $mode: $(grep '=== RTT' "$EVAL/fake_rtt_${d}_${tag}.log")"
    rx $d "pkill -f 'topic_tools.*relay' || true" >/dev/null 2>&1
  done
done
"$(dirname "$0")/15_pico_port_check.sh"
dc restart >/dev/null; sleep 6   # Unity を接続する前にまっさらにする（FR-F1-9）
log "done in $(( $(date +%s) - t0 ))s. summary: $EVAL/10_docker.summary.txt"
