#!/usr/bin/env bash
set -euo pipefail

if (( $# != 1 )); then
    echo 'Usage: bash scripts/merge-code.sh <source-branch>' >&2
    exit 2
fi

cd -- "$(git rev-parse --show-toplevel)"
if git rev-parse --verify --quiet MERGE_HEAD >/dev/null ||
    [[ -n "$(git status --porcelain --untracked-files=no)" ]]; then
    echo 'Finish the current merge and commit any tracked changes before starting.' >&2
    exit 2
fi
git cat-file -e HEAD:README.md

merge_status=0
git merge --no-ff --no-commit -- "$1" || merge_status=$?
if ! git rev-parse --verify --quiet MERGE_HEAD >/dev/null; then
    exit "$merge_status"
fi

git restore --source=HEAD --staged --worktree -- README.md
if [[ -n "$(git diff --name-only --diff-filter=U)" ]]; then
    echo 'Target README.md preserved. Resolve the remaining conflicts before committing.' >&2
    exit 1
fi
echo 'Target README.md preserved. Review the staged changes and commit the merge.'
