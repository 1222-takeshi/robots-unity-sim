#!/usr/bin/env bash
# Endpoint（と START_FOXGLOVE=1 なら foxglove_bridge）のポートが LISTEN（state 0A）かを /proc/net/tcp{,6} で確認する。
# 注意: Endpoint に接続して確かめると、Endpoint の送信キューが新しい接続に切り替わり、
#       接続中の Unity に ROS→Unity のメッセージが届かなくなる（検証環境で再現）。
set -e
listening() {
  local hex; hex=$(printf '%04X' "$1")
  grep -qiE "^ *[0-9]+: [0-9A-F]+:${hex} [0-9A-F]+:0000 0A" /proc/net/tcp /proc/net/tcp6 2>/dev/null
}
listening "${ROS_TCP_PORT:-10000}"
if [ "${START_FOXGLOVE:-1}" = "1" ]; then listening "${FOXGLOVE_PORT:-8765}"; fi
