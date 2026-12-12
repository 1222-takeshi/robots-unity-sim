#!/usr/bin/env bash
# 手順 1-3: Unity Hub を Homebrew で入れる（Homebrew がなければ何もせずに終了し、dmg を案内する）
SCRIPT_TAG=05_install_hub; source "$(dirname "$0")/lib.sh"
if [ -d "/Applications/Unity Hub.app" ]; then result unity_hub PASS "already installed"; exit 0; fi
if ! command -v brew >/dev/null; then
  result unity_hub SKIP "Homebrew なし。https://unity.com/download から Unity Hub の dmg を入れてください"; exit 0; fi
brew install --cask unity-hub 2>&1 | tee -a "$EVAL/05_install_hub.log"
result unity_hub "$( [ -d '/Applications/Unity Hub.app' ] && echo PASS || echo FAIL)" "brew install --cask unity-hub"
