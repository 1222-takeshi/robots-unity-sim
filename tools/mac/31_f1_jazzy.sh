#!/usr/bin/env bash
# 手順 2-5（Jazzy）。既定で AC-F1-5（再起動）は省く（2-5 は AC-F1-1〜4）。
#   --prepare: ros-jazzy を毎回作り直し（up -d --force-recreate。restart では環境変数が変わらないため）、
#              Endpoint の executor が期待どおり（既定 st）かを printenv とコンテナのログで確かめる。違えば FAIL。
#   引数なし : executor を確かめてから 30_f1.sh jazzy を実行する（違えば FAIL で止まる）。
#   mt と比べるとき（任意）: JAZZY_ENDPOINT_EXECUTOR=mt F1_JAZZY_EXPECT_EXECUTOR=mt 31_f1_jazzy.sh --prepare
cd "$(dirname "$0")" || exit 1
SCRIPT_TAG=${F1_TAG:-30_f1_jazzy}; source ./lib.sh
EXPECT="${F1_JAZZY_EXPECT_EXECUTOR:-st}"
check_executor() {
  local env_ex log_ex i
  env_ex=$(dc exec -T ros-jazzy printenv ENDPOINT_EXECUTOR 2>/dev/null | tr -d '\r')
  log_ex=""
  for i in $(seq 1 20); do
    log_ex=$(dc logs --no-color ros-jazzy 2>/dev/null | sed -n 's/.*\[endpoint_exec\] executor=\([a-z]*\).*/\1/p' | tail -1)
    { [ -n "$log_ex" ] || [ "$env_ex" = mt ]; } && break; sleep 1
  done
  # mt のときは上流の起動方法（ros2 run）なので、ログの行は出ない
  [ "$env_ex" = mt ] && [ -z "$log_ex" ] && log_ex=mt
  if [ "$env_ex" = "$EXPECT" ] && [ "$log_ex" = "$EXPECT" ]; then
    result jazzy_executor PASS "ENDPOINT_EXECUTOR=$env_ex（ログ executor=$log_ex）"
  else
    result jazzy_executor FAIL "ENDPOINT_EXECUTOR=${env_ex:-なし} ログ executor=${log_ex:-なし}（期待 $EXPECT。31_f1_jazzy.sh --prepare で作り直す）"
    return 1
  fi
}
if [ "${1:-}" = "--prepare" ]; then
  dc up -d --force-recreate ros-jazzy || { result jazzy_recreate FAIL "up -d --force-recreate ros-jazzy"; exit 1; }
  sleep 5
  check_executor || exit 1
  echo "ros-jazzy recreated (executor=$EXPECT). Unity で F1Test_Jazzy を Play してください"; exit 0
fi
check_executor || exit 1
exec ./30_f1.sh jazzy --skip-restart "$@"
