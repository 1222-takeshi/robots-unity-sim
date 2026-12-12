#!/usr/bin/env bash
# tools/mac/*.sh 共通（Mac 上で実行。macOS 標準の bash 3.2 でも動くように書く）
# 環境変数:
#   F1_VARIANT=upstream|fork   （既定 upstream。fork は分岐②: docker/compose.fork.yaml と manifest.f1.fork.json）
#   F1_RUN_ID=...              （既定: eval/.current_run があればそれ、なければ YYYYMMDD-HHMM_simbase_f1 を新規作成）
#   UNITY=/path/to/Unity.app/Contents/MacOS/Unity （既定: Hub の標準と追加インストール先から 6000.0.* の最新を探す）
set -o pipefail
TZ=Asia/Tokyo; export TZ
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
F1_VARIANT="${F1_VARIANT:-upstream}"
COMPOSE_FILES="-f $REPO/docker/compose.yaml"
[ "$F1_VARIANT" = "fork" ] && COMPOSE_FILES="$COMPOSE_FILES -f $REPO/docker/compose.fork.yaml"
# 2輪車両の ws（あるときだけマウント。docker/compose.ddr.yaml）
export DDR_WS="${DDR_WS:-$HOME/workspace/diff-drive-robot/ros2_ws/src}"
if [ -d "$DDR_WS" ]; then COMPOSE_FILES="$COMPOSE_FILES -f $REPO/docker/compose.ddr.yaml"; DDR_MOUNT=1; else DDR_MOUNT=0; fi
mkdir -p "$REPO/eval"
if [ -z "${F1_RUN_ID:-}" ]; then
  if [ -f "$REPO/eval/.current_run" ]; then F1_RUN_ID="$(cat "$REPO/eval/.current_run")"
  else F1_RUN_ID="$(date +%Y%m%d-%H%M)_simbase_f1"; echo "$F1_RUN_ID" > "$REPO/eval/.current_run"; fi
fi
EVAL="$REPO/eval/$F1_RUN_ID"; mkdir -p "$EVAL"
EDITOR_LOG="$HOME/Library/Logs/Unity/Editor.log"

dc() { docker compose $COMPOSE_FILES "$@"; }
# コンテナ内で ROS コマンドを実行: rx humble 'ros2 topic list'
rx() { local d=$1; shift; dc exec -T "ros-$d" ros-env bash -c "$*"; }
port_of() { [ "$1" = "jazzy" ] && echo 10001 || echo 10000; }
log() { echo "[$(date '+%H:%M:%S')] $*" | tee -a "$EVAL/${SCRIPT_TAG:-run}.log"; }
result() { # result <AC-ID> <PASS|FAIL|SKIP|INFO> <detail>
  printf '%-10s %-5s %s\n' "$1" "$2" "$3" | tee -a "$EVAL/${SCRIPT_TAG:-run}.summary.txt"; }

# Python: Mac に python3 が使えればそれを、なければ ros-humble コンテナの python3 を使う（パスはリポジトリ配下に限る）
have_host_python() { xcode-select -p >/dev/null 2>&1 && /usr/bin/python3 -c 'import sys' >/dev/null 2>&1; }
pyrun() { # pyrun <script under repo> args...（引数のパスもリポジトリ配下なら変換する）
  if have_host_python; then /usr/bin/python3 "$@"; return; fi
  local args=() a; for a in "$@"; do args+=("${a/#$REPO//robots-unity-sim}"); done
  dc exec -T ros-humble python3 "${args[@]}"
}

find_unity() {
  if [ -n "${UNITY:-}" ]; then echo "$UNITY"; return; fi
  local cands="" sec
  sec="$HOME/Library/Application Support/UnityHub/secondaryInstallPath.json"
  local extra=""; [ -f "$sec" ] && extra="$(tr -d '"' < "$sec")"
  for base in /Applications/Unity/Hub/Editor "$extra"; do
    [ -n "$base" ] && [ -d "$base" ] && cands="$cands$(ls -d "$base"/6000.0.* 2>/dev/null)"$'\n'
  done
  local best; best="$(echo "$cands" | grep -v '^$' | sort -t. -k3 -V | tail -1)"
  [ -n "$best" ] && echo "$best/Unity.app/Contents/MacOS/Unity"
}
