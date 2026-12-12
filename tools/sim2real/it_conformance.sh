#!/usr/bin/env bash
# このツリーの so101_hardware（ros2_ws/src/so101_hardware）への適合試験: R-02, R-03, R-06, R-23。
source "$(dirname "$0")/lib.sh"
export S2R_TOOLS="$TOOLS"
SRC="$(dirname "$TOOLS")/../ros2_ws/src/sim2real_drivers/conformance"
[ -d "$SRC" ] || SRC=/repo/ros2_ws/src/sim2real_drivers/conformance
cd "$SRC"
for f in test_so101_r02.py test_so101_r03.py test_so101_r23.py test_so101_r06.py test_so101_r06_node.py test_so101_replay.py; do
  echo "=== $f"
  python3 -m pytest "$f" -p no:cacheprovider -q -rA --tb=line 2>&1 | grep -E "^(PASSED|FAILED|ERROR|SKIPPED)|passed|failed" | sed "s#^#  #"
done
