#!/usr/bin/env bash
# 手順 2-1: Unity プロジェクトを batchmode で用意する（Unity エディタは閉じておくこと。プロジェクトのロックが競合する）
#  1) unity/ に ProjectSettings がなければ、一時フォルダに -createProject して ProjectSettings と Packages/manifest.json を写す
#  2) manifest に固定版をマージ（F1_VARIANT=fork なら hijimasa のフォーク）
#  3) -executeMethod Configure（ROS2 define、Active Input Handling=Both、runInBackground、Fixed Timestep 0.005）
#  4) -executeMethod BuildScenes（F1Test_Humble / F1Test_Jazzy）→ ログから AC-F1-6 を判定
#  5) ProjectSettings/TimeManager.asset の Fixed Timestep が 0.005 か確かめる（違えば FAIL）
# Personal ライセンスで batchmode が使えなければ GUI で同じ操作をする（docs/F1_README.md「batchmode が使えない場合」）
SCRIPT_TAG=20_unity_project; source "$(dirname "$0")/lib.sh"
U="$(find_unity)"; [ -x "$U" ] || { result unity FAIL "Unity 6000.0.* が見つからない（UNITY=... で指定可）"; exit 1; }
P="$REPO/unity"
result unity INFO "$U"
if [ ! -f "$P/ProjectSettings/ProjectVersion.txt" ]; then
  TD="$(mktemp -d)"; T="$TD/rus_f1_template"
  "$U" -batchmode -quit -createProject "$T" -logFile "$EVAL/20_create.log"
  [ -f "$T/ProjectSettings/ProjectVersion.txt" ] || { result create FAIL "createProject 失敗（$EVAL/20_create.log）"; exit 1; }
  mkdir -p "$P/Packages"; cp -R "$T/ProjectSettings" "$P/"
  [ -f "$P/Packages/manifest.json" ] || cp "$T/Packages/manifest.json" "$P/Packages/manifest.json"
  result create PASS "template from -createProject"
  case "$TD" in */tmp.*) rm -rf "$TD";; esac
fi
frag="$REPO/tools/mac/manifest.f1.json"; [ "$F1_VARIANT" = fork ] && frag="$REPO/tools/mac/manifest.f1.fork.json"
pyrun "$REPO/tools/mac/merge_manifest.py" "$P/Packages/manifest.json" "$frag" | tee -a "$EVAL/20_unity_project.log"
"$U" -batchmode -quit -projectPath "$P" -executeMethod Robots.F1.Editor.F1ProjectSetup.Configure -logFile "$EVAL/20_configure.log"
rc1=$?
"$U" -batchmode -quit -projectPath "$P" -executeMethod Robots.F1.Editor.F1ProjectSetup.BuildScenes -logFile "$EVAL/20_scenes.log"
rc2=$?
ver=$(sed -n 's/^m_EditorVersion: //p' "$P/ProjectSettings/ProjectVersion.txt")
result FR-F1-1 INFO "Unity version=$ver"
grep -h -E 'error CS[0-9]+' "$EVAL/20_configure.log" "$EVAL/20_scenes.log" | sort -u > "$EVAL/20_compile_errors.txt"
grep -h -E 'warning CS0618|warning CS0612' "$EVAL/20_configure.log" "$EVAL/20_scenes.log" | sort -u > "$EVAL/20_obsolete_warnings.txt"
ne=$(wc -l < "$EVAL/20_compile_errors.txt" | tr -d ' '); nw=$(wc -l < "$EVAL/20_obsolete_warnings.txt" | tr -d ' ')
result AC-F1-6 "$( [ "$ne" = 0 ] && [ $rc1 -eq 0 ] && [ $rc2 -eq 0 ] && echo PASS || echo FAIL)" "compile errors=$ne obsolete warnings=$nw (rc=$rc1/$rc2)"
grep -h '\[F1\] setup' "$EVAL/20_configure.log" "$EVAL/20_scenes.log" | tee -a "$EVAL/20_unity_project.log"
grep -q 'activeInputHandler: 2' "$P/ProjectSettings/ProjectSettings.asset" && result FR-F1-8 PASS "activeInputHandler: 2" || result FR-F1-8 FAIL "activeInputHandler が 2 でない"
if [ -f "$P/Packages/packages-lock.json" ]; then
  cp "$P/Packages/packages-lock.json" "$EVAL/packages-lock.json"
  # com.unity.robotics.* の version と git の hash（解決されたコミット）を記録する
  grep -A6 -E '"com\.unity\.robotics\.' "$P/Packages/packages-lock.json" | grep -E 'robotics|"version"|"hash"' | tee "$EVAL/20_package_versions.txt"
fi
# Fixed Timestep（Configure で 0.005 を設定）。保存されていなければ FAIL
#   書式は 2 通り: 「Fixed Timestep: 0.005」（小数）か、Unity 6 の有理数（m_Count と m_Rate の m_Numerator / m_Denominator）
TM="$P/ProjectSettings/TimeManager.asset"
cp "$TM" "$EVAL/TimeManager.asset" 2>/dev/null
ft=$(awk '
  /Fixed Timestep:/ { inft=1; v=$0; sub(/.*Fixed Timestep:[ \t]*/, "", v); if (v != "") { dec=v; inft=0 }; next }
  inft && /m_Count:/ { c=$2; next }
  inft && /m_Denominator:/ { den=$2; next }
  inft && /m_Numerator:/ { num=$2; next }
  inft && /^  [A-Za-z]/ && !/^    / { inft=0 }
  END {
    if (dec != "") { printf "%.9f", dec + 0; exit }
    if (c != "" && num + 0 > 0) { if (den == "") den = 1; printf "%.9f", c * den / num; exit }
  }' "$TM" 2>/dev/null)
if [ -n "$ft" ] && awk -v v="$ft" 'BEGIN { d = v - 0.005; if (d < 0) d = -d; exit !(d < 1e-6) }'; then
  result fixed_timestep PASS "Fixed Timestep=$ft（TimeManager.asset）"
else
  result fixed_timestep FAIL "Fixed Timestep=${ft:-読めない}（0.005 であること。$TM）"
  exit 1
fi
