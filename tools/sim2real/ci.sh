#!/usr/bin/env bash
# P1 の CI: ros-humble / ros-jazzy のコンテナ（使い捨て）でビルド・試験・統合確認を行う。常駐コンテナには触らない。
#
#   tools/sim2real/ci.sh humble|jazzy [build|it|all]
#
# so101_hardware はこのツリーの ros2_ws/src にあるものをそのままビルドする。結果は OUT（既定 /tmp/s2r_p1/<distro>）に残る。
set -euo pipefail
DISTRO="${1:?humble|jazzy}"
STEP="${2:-all}"
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${OUT:-/tmp/s2r_p1/$DISTRO}"
rm -rf "$OUT"; mkdir -p "$OUT"
docker run --rm --platform linux/arm64 --name "s2r-p1-$DISTRO-$$" \
  -v "$REPO:/repo:ro" -v "$OUT:/out" \
  -e DISTRO="$DISTRO" -e STEP="$STEP" "robots-unity-sim/ros-$DISTRO:f1" bash /repo/tools/sim2real/ci_inside.sh
