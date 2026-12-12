#!/usr/bin/env bash
# 手順 2-6: ログと版の情報を eval/<run_id>/ に集め、分岐判定用の要約を作る
#   合格（AC-F1-1/2/6 はすべて PASS）と書くのは、次がすべてそろったときだけ:
#     - humble と jazzy の 30_f1_<d>.summary.txt があり、それぞれに AC-F1-1、AC-F1-2、AC-F1-6 の PASS 行がある
#     - 20_unity_project.summary.txt に AC-F1-6 の PASS 行がある
#     - どこにも AC-F1-1/2/6 の FAIL 行がない
#     - 20_unity_project.summary.txt に fixed_timestep の PASS 行があり、FAIL 行がない（Fixed Timestep 0.005）
#     - 実行中の ros-humble と ros-jazzy の ENDPOINT_EXECUTOR がどちらも st（違えば FAIL）
#   ファイルや行が欠けていれば「未実施」として FAIL にする（途中で止まった試験を合格と数えない）
#   run_id の方針: summary は追記式なので、1 つの run_id は 1 回の通し試験だけに使う。やり直すときは新しい run_id
#   （F1_RUN_ID=... か eval/.current_run を消す）で 20 から行う。この run_id で 40 が一度でも動いていたら、上書きせずに止まる
SCRIPT_TAG=40_collect; source "$(dirname "$0")/lib.sh"
if [ -e "$EVAL/f1_result_summary.md" ] || [ -s "$EVAL/40_collect.summary.txt" ]; then
  echo "STOP: run_id=$F1_RUN_ID は既に 40_collect.sh で集計済み（$EVAL）。上書きしない。新しい run_id でやり直す: F1_RUN_ID=\$(date +%Y%m%d-%H%M)_simbase_f1 または rm $REPO/eval/.current_run" >&2
  exit 2
fi
cp "$EDITOR_LOG" "$EVAL/Editor.log" 2>/dev/null; cp "$HOME/Library/Logs/Unity/Editor-prev.log" "$EVAL/" 2>/dev/null
cp "$REPO/unity/ProjectSettings/ProjectVersion.txt" "$EVAL/" 2>/dev/null
cp "$REPO/unity/Packages/manifest.json" "$EVAL/manifest.json" 2>/dev/null
cp "$REPO/unity/Packages/packages-lock.json" "$EVAL/packages-lock.json" 2>/dev/null
: > "$EVAL/versions.txt"
for d in humble jazzy; do
  dc logs --no-color ros-$d > "$EVAL/docker_$d.log" 2>&1
  echo "ros-$d: $(rx $d 'cat /opt/ros_tcp_ws/ENDPOINT_VERSION' 2>/dev/null | tr -d '\r')" >> "$EVAL/versions.txt"
  ex=$(dc exec -T ros-$d printenv ENDPOINT_EXECUTOR 2>/dev/null | tr -d '\r')
  echo "ros-$d executor: ENDPOINT_EXECUTOR=${ex:-不明}" >> "$EVAL/versions.txt"
  echo "ros-$d image: $(docker inspect -f '{{.Image}}' rus-ros-$d 2>/dev/null)" >> "$EVAL/versions.txt"
done
{ echo "repo HEAD: $(git -C "$REPO" rev-parse HEAD)"; echo "variant: $F1_VARIANT"; docker version --format 'docker server {{.Server.Version}}'
  grep -h 'm_EditorVersion' "$EVAL/ProjectVersion.txt" 2>/dev/null; } >> "$EVAL/versions.txt"

# 判定（未実施 = ファイルか PASS 行がない、失敗 = FAIL 行がある）
missing=""; failed=""
for d in humble jazzy; do
  ex=$(sed -n "s/^ros-$d executor: ENDPOINT_EXECUTOR=//p" "$EVAL/versions.txt")
  [ "$ex" = st ] || failed="$failed $d:executor=${ex:-不明}"
done
for d in humble jazzy; do
  f="$EVAL/30_f1_$d.summary.txt"
  if [ ! -s "$f" ]; then missing="$missing $d:30_f1_$d.summary.txt"; continue; fi
  for ac in 1 2 6; do
    grep -qE "^AC-F1-$ac +PASS" "$f" || missing="$missing $d:AC-F1-$ac"
    grep -qE "^AC-F1-$ac +FAIL" "$f" && failed="$failed $d:AC-F1-$ac"
  done
  grep -qE "^${d}_executor +FAIL" "$f" && failed="$failed $d:executor_check"
done
f="$EVAL/20_unity_project.summary.txt"
if [ ! -s "$f" ]; then missing="$missing unity:20_unity_project.summary.txt"
else
  grep -qE "^AC-F1-6 +PASS" "$f" || missing="$missing unity:AC-F1-6"
  grep -qE "^AC-F1-6 +FAIL" "$f" && failed="$failed unity:AC-F1-6"
  grep -qE "^fixed_timestep +PASS" "$f" || missing="$missing unity:fixed_timestep"
  grep -qE "^fixed_timestep +FAIL" "$f" && failed="$failed unity:fixed_timestep"
fi
if [ -z "$missing$failed" ]; then F1_VERDICT=PASS; else F1_VERDICT=FAIL; fi
result F1_verdict "$F1_VERDICT" "未実施=[${missing# }] FAIL=[${failed# }]"

{
  echo "# F1 結果要約 ($F1_RUN_ID)"; echo; echo '```'; cat "$EVAL/versions.txt"; echo '```'
  for f in 00_check 10_docker 15_pico_port_check 18_batchmode_license 20_unity_project 30_f1_humble 30_f1_jazzy 50_player; do
    [ -f "$EVAL/$f.summary.txt" ] && { echo; echo "## $f"; echo '```'; cat "$EVAL/$f.summary.txt"; echo '```'; }
  done
  echo; echo "## 分岐判定（判定に使うのは AC-F1-1/2/6。Humble と Jazzy の両方）"
  echo "- F1_VERDICT: $F1_VERDICT"
  if [ "$F1_VERDICT" = PASS ]; then
    echo "- AC-F1-1/2/6 はすべて PASS → 現在の段（$F1_VARIANT）で続ける（A または B）"
  else
    [ -n "$missing" ] && echo "- 未実施（ファイルか PASS 行がない）:${missing}"
    [ -n "$failed" ] && echo "- FAIL:${failed}"
    echo "- 未実施があれば、その試験をやり直す。FAIL があれば次の段へ（upstream なら ② hijimasa のフォーク: F1_VARIANT=fork で 10_docker.sh（build）→20_unity_project.sh→2-4/2-5 をやり直す）"
  fi
  echo "- AC-F1-3（RTT）と AC-F1-4（負荷）は分岐の判定に使わない。上流で FAIL の場合は NFR-F3-8（F3 で上流のままか②に替えるか）の材料として記録する"
  grep -h 'AC-F1-3\|AC-F1-4' "$EVAL"/30_f1_*.summary.txt 2>/dev/null | sed 's/^/  - /'
} > "$EVAL/f1_result_summary.md"
log "collected into $EVAL (f1_result_summary.md, F1_VERDICT=$F1_VERDICT)"
[ "$F1_VERDICT" = PASS ]
