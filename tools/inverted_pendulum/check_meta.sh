#!/usr/bin/env bash
# コミット前チェック: unity/Assets/Robots/InvertedPendulum 配下のファイルとフォルダに .meta がそろっているか。
# Unity プロジェクト（unity/ProjectSettings/ProjectVersion.txt）がまだない場合は、.meta が生成されないので SKIP する。
# 使い方: tools/inverted_pendulum/check_meta.sh [--strict]
#   終了コード: OK なら 0、欠けや孤立した .meta があれば 1。SKIP は 0、ただし --strict では 1
set -euo pipefail
STRICT=0
case "${1:-}" in --strict) STRICT=1;; "") ;; *) echo "usage: $0 [--strict]" >&2; exit 2;; esac
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
TARGET="unity/Assets/Robots/InvertedPendulum"
cd "$REPO"
if [ ! -f unity/ProjectSettings/ProjectVersion.txt ]; then
  if [ $STRICT -eq 1 ]; then
    echo "FAIL  .meta check: Unity プロジェクトがない（unity/ProjectSettings/ProjectVersion.txt なし）。--strict なので SKIP を FAIL として扱う"
    exit 1
  fi
  echo "SKIP  .meta check: Unity プロジェクトがまだない（unity/ProjectSettings/ProjectVersion.txt なし）"
  exit 0
fi
fail=0
# 追跡予定のファイル（index と未追跡で ignore されないもの）。日本語名・空白を含む名前もそのまま扱うよう -z で読む
while IFS= read -r -d '' f; do
  case "$f" in *.meta) m="${f%.meta}"; [ -e "$m" ] || { echo "FAIL  孤立した .meta: $f"; fail=1; }; continue;; esac
  [ -f "$f.meta" ] || { echo "FAIL  .meta がない: $f"; fail=1; }
  git ls-files --error-unmatch "$f.meta" >/dev/null 2>&1 || git ls-files --others --exclude-standard -- "$f.meta" | grep -q . \
    || { echo "FAIL  .meta がコミット対象になっていない: $f.meta"; fail=1; }
done < <( { git -c core.quotepath=off ls-files -z -- "$TARGET"; git -c core.quotepath=off ls-files -z --others --exclude-standard -- "$TARGET"; } | sort -zu )
# フォルダの .meta
while IFS= read -r d; do
  [ -f "$d.meta" ] || { echo "FAIL  フォルダの .meta がない: $d"; fail=1; }
done < <(find "$TARGET" -type d)
[ $fail -eq 0 ] && echo "PASS  .meta check: $TARGET 配下に欠けなし" || exit 1
