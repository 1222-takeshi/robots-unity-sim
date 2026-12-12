#!/usr/bin/env bash
# 手順 2-0（エディタのインストールと Personal ライセンスの有効化が終わった直後、2-1 の前）: Personal ライセンスのまま batchmode が使えるかを確かめる。
#   Unity エディタは閉じておく。-batchmode -quit -projectPath <path> -logFile - を実行し、ライセンスのエラーが出ないかを見る。
#   <path> は unity/ にプロジェクトがあればそれ、なければ使い捨ての一時プロジェクト（-createProject で作ってから -projectPath で開く）。
#   結果: eval/<run_id>/18_batchmode_license.summary.txt と 18_batchmode_license.log
#   PASS → 2-1（20_unity_project.sh）へ。FAIL → docs/F1_README.md「batchmode が使えない場合」（GUI で同じ操作）。50_player.sh も使えない
SCRIPT_TAG=18_batchmode_license; source "$(dirname "$0")/lib.sh"
U="${UNITY:-$(find_unity)}"; [ -x "$U" ] || { result license_batchmode FAIL "Unity が見つからない（UNITY=... で指定）"; exit 1; }
if pgrep -fl "Unity.app/Contents/MacOS/Unity" | grep -v -- '-batchmode' | grep -q Unity; then result license_batchmode FAIL "Unity エディタが起動している。閉じてから"; exit 1; fi
L="$EVAL/18_batchmode_license.log"; : > "$L"
if [ -f "$REPO/unity/ProjectSettings/ProjectVersion.txt" ]; then P="$REPO/unity"
else
  P="${TMPDIR:-/tmp}/f1_license_probe_$$"
  echo "### -createProject $P" >> "$L"
  "$U" -batchmode -quit -createProject "$P" -logFile - >> "$L" 2>&1; echo "### exit=$?" >> "$L"
fi
echo "### -batchmode -quit -projectPath $P -logFile -" >> "$L"
t0=$(date +%s); "$U" -batchmode -quit -projectPath "$P" -logFile - >> "$L" 2>&1; rc=$?; dt=$(( $(date +%s) - t0 ))
# ライセンス関係の行（エラーかどうかの判定は文言で行う【要検証: Unity 6 の実際の文言】）
grep -i 'licens' "$L" > "$EVAL/18_license_lines.txt"
err=$(grep -i -E 'no valid .*licen|licen[cs]e.*(error|fail|invalid|expired|not (found|activated))|(error|fail).*licen|activate your license|com\.unity\.editor\.headless' "$L" | head -5)
# exit=0 でエラー行なし → PASS。exit=0 でもライセンスのエラー行がある → WARN（Unity は一時的なトークン更新の失敗も Error と書くことがあるので、18_license_lines.txt を読んで判断する）。exit≠0 → FAIL
if [ $rc -ne 0 ]; then v=FAIL; elif [ -n "$err" ]; then v=WARN; else v=PASS; fi
result license_batchmode $v "exit=$rc ${dt}s project=$P license_err=[${err}]（ライセンス関係の行は 18_license_lines.txt）"
result unity_version INFO "$(basename "$(dirname "$(dirname "$(dirname "$(dirname "$U")")")")")"
case "$P" in */f1_license_probe_*) rm -rf "$P";; esac
