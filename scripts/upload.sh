#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd -- "$project_dir"

if [[ "$(git rev-parse --show-toplevel 2>/dev/null || true)" != "$project_dir" ]]; then
    printf '错误：当前工程的 Git 仓库尚未配置。\n' >&2
    exit 1
fi
branch="$(git symbolic-ref --quiet --short HEAD)" || {
    printf '错误：请先切回需要上传的分支。\n' >&2
    exit 1
}
if ! git remote get-url origin >/dev/null 2>&1; then
    printf '错误：当前工程没有配置 origin 上传地址。\n' >&2
    exit 1
fi
if [[ -n "$(git ls-files --unmerged)" ]]; then
    printf '错误：请先处理工程里的合并冲突。\n' >&2
    exit 1
fi

if [[ -n "$(git status --porcelain --untracked-files=normal)" ]]; then
    message="${*:-}"
    while [[ ! "$message" =~ [^[:space:]] ]]; do
        if ! IFS= read -r -p '请输入本次版本名称（提交说明）：' message; then
            printf '\n已取消，尚未提交或上传。\n' >&2
            exit 1
        fi
    done
    git add --all -- .
    if ! git diff --cached --quiet; then
        git commit -m "$message"
    fi
else
    printf '没有新的文件修改，继续上传已有提交。\n'
fi

# Ask for GitHub username/token in the terminal; do not read or save cached credentials.
GIT_ASKPASS= GIT_TERMINAL_PROMPT=1 git -c credential.helper= push --set-upstream origin "$branch"
printf 'DogH7 上传完成。\n'
