#!/usr/bin/env bash
# 手順 1-2: Mac の前提確認（読み取りだけ）。結果は eval/<run_id>/00_check.summary.txt
SCRIPT_TAG=00_check; source "$(dirname "$0")/lib.sh"
log "run_id=$F1_RUN_ID repo=$REPO variant=$F1_VARIANT"
result arch "$( [ "$(uname -m)" = arm64 ] && echo PASS || echo FAIL)" "uname -m=$(uname -m)"
result macos INFO "$(sw_vers -productVersion 2>/dev/null) build $(sw_vers -buildVersion 2>/dev/null)"
result mem INFO "$(( $(sysctl -n hw.memsize) / 1024 / 1024 / 1024 )) GB"
result disk INFO "$(df -h "$HOME" | awk 'NR==2{print $4" free on "$9}')"
if docker version --format '{{.Server.Version}}' >/dev/null 2>&1; then
  result docker PASS "server=$(docker version --format '{{.Server.Version}}') context=$(docker context show 2>/dev/null)"
  mem_b=$(docker info --format '{{.MemTotal}}'); ncpu=$(docker info --format '{{.NCPU}}')
  mem_m=$(( mem_b / 1024 / 1024 ))
  # Mac の実測値（10/17）: Docker 20.10.22 / Compose v2.15.1 / VM メモリ約 7.8GB。F1 はコンテナ2つ（Python の Endpoint、foxglove_bridge）だけなので
  # 6GB 以上なら変更しない。4〜6GB は WARN、4GB 未満は FAIL（Docker Desktop > Settings > Resources で増やす）【推定値】
  if [ "$mem_m" -ge 6000 ]; then r=PASS; elif [ "$mem_m" -ge 4000 ]; then r=WARN; else r=FAIL; fi
  result docker_res $r "VM memory=${mem_m}MB cpus=$ncpu（6GB 以上で可。実測 約 7.8GB）"
  result docker_versions INFO "engine=$(docker version --format '{{.Server.Version}}') $(docker compose version 2>/dev/null | head -1)（compose.yaml は v2.15.1 で config 検証済み）"
  result docker_arch INFO "$(docker info --format '{{.Architecture}} {{.OperatingSystem}}')"
else
  result docker FAIL "docker が応答しない（Docker Desktop を起動する）"
fi
result brew "$(command -v brew >/dev/null && echo PASS || echo INFO)" "$(command -v brew || echo 'Homebrew なし（Unity Hub は dmg で入れる）')"
result unity_hub INFO "$( [ -d '/Applications/Unity Hub.app' ] && echo 'installed' || echo 'not installed')"
result unity_editor INFO "$(find_unity || echo 'Unity 6000.0.* が見つからない')"
result python3 INFO "$(have_host_python && /usr/bin/python3 --version || echo 'Mac の python3 なし → コンテナの python3 を使う')"
# Package Manager の git URL 依存には git コマンドが必要（https://docs.unity3d.com/6000.0/Documentation/Manual/upm-git.html）
if xcode-select -p >/dev/null 2>&1 && git --version >/dev/null 2>&1; then result git_cli PASS "$(git --version) ($(xcode-select -p))"
else result git_cli FAIL "git がない。xcode-select --install を実行する（GUI のダイアログ、約5〜10分）"; fi
result git_head INFO "$(git -C "$REPO" rev-parse --short HEAD 2>/dev/null) $(git -C "$REPO" status --porcelain | wc -l | tr -d ' ') changed files"
