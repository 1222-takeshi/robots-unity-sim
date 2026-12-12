#!/usr/bin/env bash
# 作業を始める前の確認。lib.sh は使わない。
#  1) ~/workspace/robots-unity-sim に未コミットの変更（未追跡ファイルを含む）があれば、何もせずに止めて報告する
#  2) なければ main に switch して pull（--ff-only）
# ファイルを写す機能（--install）は、成果物がリポジトリに入ったので削除した。
# Unity エディタで開くのは、この作業ツリー（~/workspace/robots-unity-sim）だけ。ほかのブランチの編集は git worktree で
# ~/workspace/robots-unity-sim-<名前> に分ける（docs/F1_README.md「作業ツリー」）。
# 使い方: 00_git_sync.sh
set -u
REPO="${RUS_REPO:-$HOME/workspace/robots-unity-sim}"
say() { echo "[00_git_sync] $*"; }
[ $# -eq 0 ] || { say "STOP: 引数は取らない（--install は削除した）"; exit 2; }
cd "$REPO" 2>/dev/null || { say "STOP: $REPO がない"; exit 2; }
git rev-parse --is-inside-work-tree >/dev/null 2>&1 || { say "STOP: $REPO は git の作業ツリーではない"; exit 2; }
say "現在: branch=$(git rev-parse --abbrev-ref HEAD) head=$(git rev-parse --short HEAD)"
git worktree list | sed 's/^/[00_git_sync] worktree: /'
dirty=$(git status --porcelain)
if [ -n "$dirty" ]; then
  say "STOP: 未コミットの変更があるので何もしない（stash や削除もしない）。変更:"
  echo "$dirty" | head -40
  exit 1
fi
if pgrep -f "Unity.app/Contents/MacOS/Unity" >/dev/null && pgrep -fl "Unity.app/Contents/MacOS/Unity" | grep -q "robots-unity-sim"; then
  say "STOP: Unity がこのプロジェクトを開いている（ブランチを切り替えない）"; exit 1
fi
git switch main || { say "STOP: main に switch できない"; exit 1; }
git pull --ff-only || { say "STOP: pull --ff-only に失敗（main がリモートと分岐している）"; exit 1; }
say "OK: main=$(git rev-parse --short HEAD)"
