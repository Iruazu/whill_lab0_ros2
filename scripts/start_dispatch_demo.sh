#!/usr/bin/env bash
# 配車あり（見学デモ）の統合起動。scripts/start_stack.sh --dispatch と同じ。
#
# 使い方: scripts/start_dispatch_demo.sh [start_stack.sh のオプション]
#   例: scripts/start_dispatch_demo.sh --speed slow
#       scripts/start_dispatch_demo.sh --domain 21 --preflight
#
# #226 で本体を start_stack.sh へ移し、実験（配車なし）と同じ土台にした。この名前を残すのは、
# runbook・demo_regression.sh・test_default_site_consistency.py と手の癖がこの名前で
# 配車ありを起動しているため。オプションの意味と終了処理は start_stack.sh のまま。
# exec で置き換えるので、Ctrl-C・HUP の扱いも本体と同じになる（この shell が間に残らない）。
# SPDX-License-Identifier: BSD-3-Clause
set -euo pipefail

exec "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/start_stack.sh" --dispatch "$@"
