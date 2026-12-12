#!/usr/bin/env bash
# 手順 2-8: macOS 用プレーヤーを batchmode でビルドし、GUI なしで AC-F1-1/2 を行う（エディタの GUI を使わずに試験を回せるかの確認）
# 前提: Unity エディタは閉じておく。【要検証】Personal で batchmode ビルドできるか、-batchmode -nographics のプレーヤーで通信が回るか
SCRIPT_TAG=50_player; source "$(dirname "$0")/lib.sh"
U="$(find_unity)"; P="$REPO/unity"
[ -x "$U" ] || { result build FAIL "Unity 6000.0.* が見つからない（UNITY=... で指定可）"; exit 1; }
"$U" -batchmode -quit -projectPath "$P" -executeMethod Robots.F1.Editor.F1ProjectSetup.BuildMacPlayer -logFile "$EVAL/50_build.log"
rc=$?; result build "$( [ $rc -eq 0 ] && [ -d "$P/Builds/F1Player.app" ] && echo PASS || echo FAIL)" "$(grep '\[F1\] setup player_build' "$EVAL/50_build.log" | tail -1)"
[ -d "$P/Builds/F1Player.app" ] || exit 1
BIN="$P/Builds/F1Player.app/Contents/MacOS/$(ls "$P/Builds/F1Player.app/Contents/MacOS" | head -1)"
for d in humble jazzy; do
  dc restart ros-$d >/dev/null; sleep 6   # FR-F1-9
  PLOG="$EVAL/player_$d.log"
  "$BIN" -batchmode -nographics -logFile "$PLOG" -rosPort "$(port_of $d)" -f1Distro "$d" -f1QuitAfter 200 -f1EvalDir "$EVAL" &
  PP=$!; sleep 8
  F1_TAG=50_player_$d "$(dirname "$0")/30_f1.sh" $d --skip-load --skip-restart --log "$PLOG"
  kill $PP 2>/dev/null; wait $PP 2>/dev/null
  grep -E '^AC-F1-(1|2)' "$EVAL/50_player_$d.summary.txt" | sed "s/^/[player $d] /" >> "$EVAL/50_player.summary.txt"
done
