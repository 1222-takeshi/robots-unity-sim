#!/usr/bin/env bash
# 手順 2-4 / 2-5: Unity が Play 中に、ROS 側から AC-F1-1〜5 を実行して判定する
#   使い方: 30_f1.sh humble [--skip-load] [--skip-restart] [--log <Unity のログ>]
#   前提: Unity で F1Test_<Distro> シーンを Play していること。Play の前に Endpoint を再起動しておく（FR-F1-9。31/30 のラッパーが行う）
#   注意: Play 中に擬似クライアント（fake_unity_client.py）や nc で同じポートに接続しないこと。
#         2本目の接続が来ると Endpoint の送信先が切り替わり、Unity に /cmd_vel が届かなくなる（検証環境で再現）。
SCRIPT_TAG=""; D=${1:?humble or jazzy}; shift
SKIP_LOAD=0; SKIP_RESTART=0; ULOG=""
while [ $# -gt 0 ]; do case "$1" in --skip-load) SKIP_LOAD=1;; --skip-restart) SKIP_RESTART=1;; --log) ULOG=$2; shift;; esac; shift; done
SCRIPT_TAG=${F1_TAG:-30_f1_$D}; source "$(dirname "$0")/lib.sh"
ULOG=${ULOG:-$EDITOR_LOG}
# summary は追記式。同じ run_id で AC の行が既にあれば、古い行が判定に混ざるので止まる（新しい run_id でやり直す）
if grep -qE '^AC-F1-' "$EVAL/$SCRIPT_TAG.summary.txt" 2>/dev/null; then
  echo "STOP: run_id=$F1_RUN_ID には $SCRIPT_TAG の結果が既にある。新しい run_id でやり直す: F1_RUN_ID=\$(date +%Y%m%d-%H%M)_simbase_f1 または rm $REPO/eval/.current_run" >&2; exit 2
fi
[ -f "$ULOG" ] || { result setup FAIL "Unity のログがない: $ULOG"; exit 1; }
off=$(wc -c < "$ULOG")             # これ以降に Unity が書いたログだけを見る
newlog() { tail -c +$((off + 1)) "$ULOG"; }
ctl() { rx $D "ros2 topic pub --once -w 1 /f1/control std_msgs/msg/String '{data: $1}' >/dev/null 2>&1"; }
log "distro=$D variant=$F1_VARIANT unity_log=$ULOG"

# --- AC-F1-1: /unity_ping を 10 秒以内に受信、連番が増える
t0=$(date +%s); got=""
for i in 1 2 3 4 5; do got=$(rx $D "timeout 4 ros2 topic echo /unity_ping --once" 2>/dev/null | grep data); [ -n "$got" ] && break; done
dt=$(( $(date +%s) - t0 ))
seqs=$(rx $D "timeout 5 ros2 topic echo /unity_ping" 2>/dev/null | sed -n "s/.*data: '\{0,1\}ping \([0-9]*\) .*/\1/p" | tr '\n' ' ')
inc=$(echo $seqs | awk '{ok=(NF>=2); for(i=2;i<=NF;i++) if ($i<=$(i-1)) ok=0; print ok}')
result AC-F1-1 "$( [ -n "$got" ] && [ $dt -le 10 ] && [ "$inc" = 1 ] && echo PASS || echo FAIL)" "first='$got' in ${dt}s, seq=[$seqs]"

# --- AC-F1-2: /cmd_vel 10Hz を 15 秒。Unity のログの x=0.1 / z=0.5 と、直近10秒の最大件数 >= 95
rx $D "timeout 15 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.5}}' >/dev/null 2>&1"
sleep 2
vals=$(newlog | grep -c 'cmd_vel recv .*linear.x=0.100 .*angular.z=0.500')
maxw=$(newlog | sed -n 's/.*cmd_vel_window .*max_10s=\([0-9]*\).*/\1/p' | sort -n | tail -1)
result AC-F1-2 "$( [ "$vals" -ge 1 ] && [ "${maxw:-0}" -ge 95 ] && echo PASS || echo FAIL)" "value lines=$vals max_10s=${maxw:-none}"

# --- AC-F1-3: RTT（relay を 70 秒動かし、Unity の rtt_result を拾う）
ctl rtt_reset
dc exec -d ros-$D ros-env ros2 run topic_tools relay /f1/rtt_ping /f1/rtt_pong
sleep 70
rx $D "pkill -f 'topic_tools.*relay' || true" >/dev/null 2>&1
rtt=$(newlog | grep 'rtt_result' | tail -1 | sed 's/.*\[F1\] //')
p50=$(echo "$rtt" | sed -n 's/.*p50_ms=\([0-9.]*\).*/\1/p'); p95=$(echo "$rtt" | sed -n 's/.*p95_ms=\([0-9.]*\).*/\1/p')
ok=$(awk -v a="${p50:-999}" -v b="${p95:-999}" 'BEGIN{print (a<=5 && b<=10)?"PASS":"FAIL"}')
result AC-F1-3 "$ok" "${rtt:-rtt_result なし}（基準 p50<=5ms, p95<=10ms。分岐の判定には使わない。Linux x86_64 の mt で上流の書き方（NoDelay なし）を測ると Humble p95=47ms、NoDelay なら 2.5ms。Mac の st の擬似クライアントでは NoDelay なしでも p95 約 3ms。Unity の Connector の値はこの試験で測る。NFR-F3-8 の判断材料として記録）"
echo "$rtt" >> "$EVAL/rtt_unity_$D.txt"

# --- AC-F1-4: 負荷試験 60 秒（任意）
if [ $SKIP_LOAD = 0 ]; then
  rx $D "python3 /robots-unity-sim/tools/ros_topic_stats.py --duration 72 --json /eval/$F1_RUN_ID/load_ros_stats_$D.json \
         /clock:rosgraph_msgs/msg/Clock /imu:sensor_msgs/msg/Imu /joint_states:sensor_msgs/msg/JointState >/dev/null 2>&1" &
  ST=$!
  rx $D "timeout 70 ros2 topic pub -r 100 /left_wheel_effort_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.1]}' >/dev/null 2>&1" &
  L=$!
  rx $D "timeout 70 ros2 topic pub -r 100 /right_wheel_effort_controller/commands std_msgs/msg/Float64MultiArray '{data: [-0.1]}' >/dev/null 2>&1" &
  R=$!
  sleep 4; ctl load_start
  wait $ST $L $R
  lr=$(newlog | grep 'load_result' | tail -1 | sed 's/.*\[F1\] //')
  echo "$lr" > "$EVAL/load_unity_$D.txt"
  verdict=$(pyrun "$REPO/tools/mac/judge_load.py" "$EVAL/load_unity_$D.txt" "$EVAL/load_ros_stats_$D.json")
  result AC-F1-4 "$(echo "$verdict" | head -1)" "$(echo "$verdict" | tail -n +2 | tr '\n' ' ')"
else
  result AC-F1-4 SKIP "--skip-load"
fi

# --- AC-F1-5: Play 中に Endpoint コンテナを再起動し、10 秒以内に /unity_ping が戻るか
if [ $SKIP_RESTART = 0 ]; then
  t0=$(date +%s); dc restart ros-$D >/dev/null; t1=$(date +%s); back=""
  while [ $(( $(date +%s) - t0 )) -lt 30 ]; do
    back=$(rx $D "timeout 2 ros2 topic echo /unity_ping --once" 2>/dev/null | grep data) && [ -n "$back" ] && break; sleep 0.5
  done
  dt=$(( $(date +%s) - t0 ))
  result AC-F1-5 "$( [ -n "$back" ] && [ $dt -le 10 ] && echo PASS || echo FAIL)" "restart -> ping back in ${dt}s（コンテナの起動時間を含む。restart 自体は $(( t1 - t0 ))s）"
else
  result AC-F1-5 SKIP "--skip-restart"
fi

# --- AC-F1-6 / 追加基準: Console に Obsolete 警告以外のエラーがないこと（この試験中に出たもの）
newlog > "$EVAL/unity_log_during_$D.txt"
grep -n -E 'error CS[0-9]+|Exception|\[Error\]|Error:|Incompatible|Invalid ROS-TCP-Endpoint|Not registered|Unknown message class' "$EVAL/unity_log_during_$D.txt" \
  | grep -v -E 'CS0618|CS0612|obsolete' > "$EVAL/unity_errors_$D.txt"
ne=$(wc -l < "$EVAL/unity_errors_$D.txt" | tr -d ' ')
result AC-F1-6 "$( [ "$ne" = 0 ] && echo PASS || echo FAIL)" "Obsolete 以外のエラーらしき行=$ne（$EVAL/unity_errors_$D.txt。目視でも確認する）"
log "summary: $EVAL/$SCRIPT_TAG.summary.txt"
