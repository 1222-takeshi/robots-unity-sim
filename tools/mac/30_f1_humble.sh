#!/usr/bin/env bash
# 手順 2-4（Humble）。
#   --prepare: ros-humble を作り直し（up -d --force-recreate。restart では環境変数が変わらないため。FR-F1-9 の再起動も兼ねる）、
#              Endpoint の executor が期待どおり（既定 st）かを printenv とコンテナのログで確かめる。違えば FAIL。
#   引数なし : executor を確かめてから 30_f1.sh humble を実行する（違えば FAIL で止まる）。
#   mt と比べるとき（任意）: HUMBLE_ENDPOINT_EXECUTOR=mt F1_HUMBLE_EXPECT_EXECUTOR=mt 30_f1_humble.sh --prepare
cd "$(dirname "$0")" || exit 1
SCRIPT_TAG=${F1_TAG:-30_f1_humble}; source ./lib.sh
EXPECT="${F1_HUMBLE_EXPECT_EXECUTOR:-st}"
check_executor() {
  local env_ex log_ex i
  env_ex=$(dc exec -T ros-humble printenv ENDPOINT_EXECUTOR 2>/dev/null | tr -d '\r')
  log_ex=""
  for i in $(seq 1 20); do
    log_ex=$(dc logs --no-color ros-humble 2>/dev/null | sed -n 's/.*\[endpoint_exec\] executor=\([a-z]*\).*/\1/p' | tail -1)
    { [ -n "$log_ex" ] || [ "$env_ex" = mt ]; } && break; sleep 1
  done
  # mt のときは上流の起動方法（ros2 run）なので、ログの行は出ない
  [ "$env_ex" = mt ] && [ -z "$log_ex" ] && log_ex=mt
  if [ "$env_ex" = "$EXPECT" ] && [ "$log_ex" = "$EXPECT" ]; then
    result humble_executor PASS "ENDPOINT_EXECUTOR=$env_ex（ログ executor=$log_ex）"
  else
    result humble_executor FAIL "ENDPOINT_EXECUTOR=${env_ex:-なし} ログ executor=${log_ex:-なし}（期待 $EXPECT。30_f1_humble.sh --prepare で作り直す）"
    return 1
  fi
}
if [ "${1:-}" = "--prepare" ]; then
  dc up -d --force-recreate ros-humble || { result humble_recreate FAIL "up -d --force-recreate ros-humble"; exit 1; }
  sleep 5
  check_executor || exit 1
  echo "ros-humble recreated (executor=$EXPECT). Unity で F1Test_Humble を Play してください"; exit 0
fi
check_executor || exit 1
exec ./30_f1.sh humble "$@"
