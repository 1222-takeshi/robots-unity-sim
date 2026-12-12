#!/usr/bin/env bash
# ci.sh から使い捨てコンテナの中で動く。
set -eo pipefail
# DDS の分離: 共有ホスト上の他プロセス（並行する CI ジョブや常駐
# プロセス）の /clock や /joint_states がテストへ混入しないよう、loopback のみに
# 閉じてドメインも CI 専用値にする。ジョブ内のプロセス同士は従来どおり発見し合う。
# lib.sh の ${ROS_DOMAIN_ID:-10} は export 済みの値を尊重するため、it ステップも
# 同じドメインになる。呼び出し側で明示指定された値はそちらを尊重する。
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
source "/opt/ros/$DISTRO/setup.bash"
if ! python3 -c 'import serial' 2>/dev/null; then
  (apt-get update -qq && apt-get install -y -qq python3-serial) >/out/apt.log 2>&1
fi
# so101_description/meshes は ../../../unity への相対 symlink なので、ws と同じ並びに unity を置く
# docs も同じ並びに置く。so101_hardware のノードは停止期限の根拠文書（docs/so101/stop_deadline.md）を
# share・モジュール・cwd から上向きに探すので、ws の親から見える場所に無いと実機起動とその試験が落ちる
mkdir -p /ws
cp -a /repo/ros2_ws /ws/ros2_ws
ln -s /repo/unity /ws/unity
ln -s /repo/tools /ws/tools
ln -s /repo/docs /ws/docs
# 個体プロファイルも同じ並びに置く（sim2real_drivers のプロファイル試験と launch が
# リポジトリ直下の profiles/diffdrive/default.yaml を上向きに探すため）
ln -s /repo/profiles /ws/profiles
cd /ws/ros2_ws
if [[ "$STEP" == build || "$STEP" == all ]]; then
  colcon build --event-handlers console_direct+ >/out/build.log 2>&1 || { tail -30 /out/build.log; exit 1; }
  source install/setup.bash
  colcon test --event-handlers console_direct+ >/out/test.log 2>&1 || true
  colcon test-result --verbose >/out/test_result.txt 2>&1 || true
  tail -3 /out/test_result.txt
fi

source /opt/ros_tcp_ws/install/setup.bash
source install/setup.bash
# R-23 適合試験が対象にする so101_hardware の試験は、このツリーのものを指す（既定の /arm は使わない）
export S2R_ARM_TESTS="${S2R_ARM_TESTS:-/ws/ros2_ws/src/so101_hardware/test}"
if [[ "$STEP" == it || "$STEP" == all ]]; then
  for f in /repo/tools/sim2real/it_*.sh; do
    echo "=== $(basename "$f")"
    bash "$f" 2>&1 | tee "/out/$(basename "$f" .sh).log" | tail -40
  done
fi
