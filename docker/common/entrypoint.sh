#!/usr/bin/env bash
# sim-foundation 共通エントリポイント（ros-humble / ros-jazzy 共用）
#  - 引数なし: foxglove_bridge と ROS-TCP-Endpoint をバックグラウンドで起動し、どちらかが落ちたらコンテナを終了
#  - 引数あり: ROS 環境を読み込んだうえでそのコマンドを実行（例: docker compose run --rm ros-humble bash）
# 環境変数（compose.yaml で上書き）:
#   ROS_IP (既定 0.0.0.0) / ROS_TCP_PORT (既定 10000) / FOXGLOVE_PORT (既定 8765) / START_FOXGLOVE (1=起動)
#   ROS_SETUP / WS_SETUP: source するファイル（試験用に差し替え可能）
set -eo pipefail

ROS_SETUP=${ROS_SETUP:-/opt/ros/${ROS_DISTRO}/setup.bash}
WS_SETUP=${WS_SETUP:-/opt/ros_tcp_ws/install/setup.bash}
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"

if [ "$#" -gt 0 ]; then
  exec "$@"
fi

ROS_IP=${ROS_IP:-0.0.0.0}
ROS_TCP_PORT=${ROS_TCP_PORT:-10000}
FOXGLOVE_PORT=${FOXGLOVE_PORT:-8765}
START_FOXGLOVE=${START_FOXGLOVE:-1}

echo "[sim-entrypoint] ROS_DISTRO=${ROS_DISTRO} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW=${RMW_IMPLEMENTATION:-default}"
echo "[sim-entrypoint] ROS-TCP-Endpoint on ${ROS_IP}:${ROS_TCP_PORT}  foxglove_bridge on 0.0.0.0:${FOXGLOVE_PORT} (START_FOXGLOVE=${START_FOXGLOVE})"

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; wait || true; }
trap cleanup TERM INT

if [ "$START_FOXGLOVE" = "1" ]; then
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:="${FOXGLOVE_PORT}" address:=0.0.0.0 &
  pids+=("$!")
fi

# ENDPOINT_EXECUTOR: mt（上流のまま MultiThreadedExecutor）| st（SingleThreadedExecutor）| events（rclpy.experimental.EventsExecutor）
#   既定は compose.yaml で決める（Humble: HUMBLE_ENDPOINT_EXECUTOR、Jazzy: JAZZY_ENDPOINT_EXECUTOR）。この変数がなければ mt。
# Jazzy の rclpy 7.1.x は MultiThreadedExecutor が遅く（rclpy #1452、修正 #1547 は Jazzy 未反映）、ROS→Unity が 100Hz に届かない（Linux の検証環境と Mac で確認）。
# st/events は Endpoint のソースを変えず、起動時に executor だけ差し替える（sim-endpoint-exec.py）
if [ "${ENDPOINT_EXECUTOR:-mt}" = "mt" ]; then
  ros2 run ros_tcp_endpoint default_server_endpoint --ros-args \
    -p ROS_IP:="${ROS_IP}" -p ROS_TCP_PORT:="${ROS_TCP_PORT}" &
else
  python3 /usr/local/bin/sim-endpoint-exec.py --ros-args \
    -p ROS_IP:="${ROS_IP}" -p ROS_TCP_PORT:="${ROS_TCP_PORT}" &
fi
pids+=("$!")

# どれか1つが終了したら全体を止める（compose の restart で復帰させる）
set +e
wait -n
rc=$?
echo "[sim-entrypoint] a child process exited (rc=${rc}); stopping container"
cleanup
exit "$rc"
