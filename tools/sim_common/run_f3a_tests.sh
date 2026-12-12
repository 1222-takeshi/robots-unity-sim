#!/usr/bin/env bash
# F3a /sim/reset の試験（合否基準は docs/sim_common/sim_reset.md「5. 試験と合否基準」）
#   使い方: tools/sim_common/run_f3a_tests.sh <humble|jazzy> <ros|unity-edit|e2e|down>
#   ros        : 専用コンテナ f3a-<distro> を起動し、sim_common_bringup を build して pytest（5.1）
#   unity-edit : Unity 6000.0.85f1 の EditMode 試験（SimResetCoreTests）
#   e2e        : Unity PlayMode 試験（SimResetE2ETests）を batchmode で起動し、コンテナ内の e2e_driver.py で S1〜S4（5.2）
#   down       : 専用コンテナを止めて消す
#   既存の rus-ros-* や runner のコンテナには触らない（専用コンテナ f3a-* だけを作る・消す）。
#   結果: eval/f3a/<distro>/（pytest.log, driver.json, unity_summary.json, unity_*.log）
set -uo pipefail
DISTRO=${1:?humble|jazzy}; PHASE=${2:?ros|unity-edit|e2e|down}
REPO=$(cd "$(dirname "$0")/../.." && pwd)
UNITY=${UNITY:-/Applications/Unity/Hub/Editor/6000.0.85f1/Unity.app/Contents/MacOS/Unity}
case "$DISTRO" in
  humble) PORT=10100; DOMAIN=110 ;;
  jazzy)  PORT=10101; DOMAIN=120 ;;
  *) echo "unknown distro $DISTRO" >&2; exit 2 ;;
esac
C=f3a-$DISTRO
OUT=$REPO/eval/f3a/$DISTRO
mkdir -p "$OUT"

up() {
  docker inspect "$C" >/dev/null 2>&1 && return 0
  docker run -d --init --platform linux/arm64 --name "$C" \
    -e ROS_IP=0.0.0.0 -e ROS_TCP_PORT=$PORT -e ROS_DOMAIN_ID=$DOMAIN -e START_FOXGLOVE=0 -e ENDPOINT_EXECUTOR=st \
    -p 127.0.0.1:$PORT:$PORT \
    -v "$REPO":/robots-unity-sim:ro -v "$REPO/eval":/eval \
    "robots-unity-sim/ros-$DISTRO:f1" >/dev/null || return 1
  for _ in $(seq 1 60); do
    [ "$(docker exec "$C" bash -c "grep -c ':$(printf '%04X' $PORT) ' /proc/net/tcp" 2>/dev/null)" -ge 1 ] && return 0
    sleep 1
  done
  echo "endpoint did not start" >&2; return 1
}

build() {
  docker exec "$C" bash -c '
    set -e; source /opt/ros/$ROS_DISTRO/setup.bash
    mkdir -p /tmp/ws/src && cp -r /robots-unity-sim/ros2_ws/src/sim_common_bringup /tmp/ws/src/
    cd /tmp/ws && colcon build --packages-select sim_common_bringup >/tmp/ws/build.log 2>&1 || { cat /tmp/ws/build.log; exit 1; }'
}

case "$PHASE" in
  down) docker rm -f "$C" >/dev/null 2>&1; exit 0 ;;
  ros)
    up && build || exit 1
    docker exec -e ROS_DOMAIN_ID=$((DOMAIN + 50)) "$C" bash -c '
      source /opt/ros/$ROS_DISTRO/setup.bash; source /tmp/ws/install/setup.bash
      cd /tmp/ws/src/sim_common_bringup && python3 -m pytest -v -p no:cacheprovider test/test_sim_reset_client.py' 2>&1 | tee "$OUT/pytest.log"
    exit "${PIPESTATUS[0]}" ;;
  unity-edit)
    "$UNITY" -batchmode -nographics -projectPath "$REPO/unity" -runTests -testPlatform EditMode \
      -testResults "$OUT/unity_edit_results.xml" -logFile "$OUT/unity_edit.log"
    rc=$?; grep -E 'total="|result="' "$OUT/unity_edit_results.xml" | head -2; exit $rc ;;
  e2e)
    up && build || exit 1
    find "$OUT" -maxdepth 1 \( -name done.flag -o -name driver.json -o -name unity_summary.json \) -delete
    SIMRESET_E2E=1 SIMRESET_ROS_IP=127.0.0.1 SIMRESET_ROS_PORT=$PORT SIMRESET_DELAYS=0,2.5,0 \
    SIMRESET_DONE_FILE="$OUT/done.flag" SIMRESET_SUMMARY="$OUT/unity_summary.json" SIMRESET_MAX_SECONDS=240 \
      "$UNITY" -batchmode -nographics -projectPath "$REPO/unity" -runTests -testPlatform PlayMode \
        -testFilter SimResetE2ETests -testResults "$OUT/unity_e2e_results.xml" -logFile "$OUT/unity_e2e.log" &
    UPID=$!
    docker exec -e ROS_DOMAIN_ID=$DOMAIN "$C" bash -c "
      source /opt/ros/\$ROS_DISTRO/setup.bash; source /tmp/ws/install/setup.bash
      python3 /tmp/ws/src/sim_common_bringup/test/e2e_driver.py --out /eval/f3a/$DISTRO/driver.json --done-file /eval/f3a/$DISTRO/done.flag --wait 200" \
      2>&1 | tee "$OUT/driver.log"
    drc=${PIPESTATUS[0]}
    wait $UPID; urc=$?
    echo "driver_rc=$drc unity_rc=$urc"
    [ "$drc" = 0 ] && [ "$urc" = 0 ] ;;
esac
