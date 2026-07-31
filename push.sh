#!/usr/bin/env bash
# 一键提交并推送所有改动。用法: ./push.sh "提交说明"
# 说明可省略,省略时用时间戳。凭据走 git credential store,无需再输 token。
set -euo pipefail
cd "$(dirname "$0")"

msg="${1:-auto: update $(date '+%Y-%m-%d %H:%M:%S')}"

if [ -z "$(git status --porcelain)" ]; then
  echo "没有改动,无需提交。"
  exit 0
fi

git add -A
git commit -q -m "$msg"
git push -q origin main
echo "已提交并推送: $msg"
