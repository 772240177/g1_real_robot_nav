#!/usr/bin/env bash
# 在仓库内运行 bash scripts/check_commit_author.sh [提交] [目标分支]
# 只检查本地 Git 历史。需要远端最新状态时，请先运行 git fetch origin。
# 返回码 0 表示提交在目标分支历史中，1 表示未找到，2 表示无法判断。
set -eu

if (( $# > 2 )); then
    echo "用法: bash $0 [提交] [目标分支]" >&2
    exit 2
fi

resolve_commit() {
    git rev-parse --verify --end-of-options "$1^{commit}" || exit 2
}

target=${2:-origin/real_robot}
commit=$(resolve_commit "${1:-HEAD}")
tip=$(resolve_commit "$target")

git log -1 --no-show-signature --format='提交    %h %s%n作者    %an <%ae>%n提交者  %cn <%ce>' "$commit" -- || exit 2
printf '目标    %s (%s)\n' "$target" "${tip:0:10}"

if git merge-base --is-ancestor "$commit" "$tip"; then
    echo '目标分支包含该提交。'
    exit 0
else
    status=$?
fi
if (( status != 1 )); then
    exit 2
fi

shallow=$(git rev-parse --is-shallow-repository) || exit 2
if [[ $shallow == true ]]; then
    echo '浅克隆的历史不完整，无法判断。' >&2
    exit 2
fi
echo '目标分支中未找到该提交。压缩合并或变基后，请核对新的提交 ID。'
exit 1
