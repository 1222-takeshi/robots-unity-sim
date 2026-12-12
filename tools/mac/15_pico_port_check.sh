#!/usr/bin/env bash
# F2 追加の受け入れ確認（2輪車両 DQ-13/17）: ros-jazzy コンテナから Mac の TCP 9000 番（仮想 Pico の待ち受け先）に届くか
# Mac 側で nc -l 9000 を立て、コンテナから host.docker.internal:9000 に1行送り、Mac 側で受け取れたら PASS。
# 前提: ros-jazzy が起動していること。Unity（仮想 Pico）が 9000 を使っているときは実行しない。
SCRIPT_TAG=15_pico_port_check; source "$(dirname "$0")/lib.sh"
PORT=${PICO_CHECK_PORT:-9000}
if lsof -nP -iTCP:$PORT -sTCP:LISTEN >/dev/null 2>&1; then
  result AC-F2-pico SKIP "Mac の $PORT はすでに使用中（$(lsof -nP -iTCP:$PORT -sTCP:LISTEN | awk 'NR==2{print $1}')）"; exit 0; fi
out="$EVAL/pico_nc_received.txt"; : > "$out"
nc -l $PORT > "$out" 2>/dev/null &   # macOS の nc は -l <port>
NC=$!; sleep 1
probe_msg="F1_PICO_PROBE_$(date +%s)"
resolved=$(rx jazzy "getent hosts host.docker.internal | awk '{print \$1}'" 2>/dev/null | tr -d '\r')
rx jazzy "echo PICO_TCP=\$PICO_TCP; exec 3<>/dev/tcp/host.docker.internal/$PORT && echo $probe_msg >&3 && echo sent" 2>&1 | tee -a "$EVAL/15_pico_port_check.log"
sleep 1; kill $NC 2>/dev/null; wait $NC 2>/dev/null
if grep -q "$probe_msg" "$out"; then result AC-F2-pico PASS "container -> host.docker.internal($resolved):$PORT OK"
else result AC-F2-pico FAIL "Mac 側で受信できない（host.docker.internal=$resolved）。Docker Desktop の設定と macOS のファイアウォールを確認"; fi
