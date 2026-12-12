#!/bin/sh
set -eu
cd "$(git rev-parse --show-toplevel)"
hook=$(git rev-parse --git-path hooks/pre-push)
if [ -L "$hook" ]; then
    echo "Refusing to follow hook symlink" >&2
    exit 1
fi
if [ -e "$hook" ] && ! cmp -s tools/ci/pre-push "$hook" && [ "${1:-}" != --force ]; then
    echo "Existing hook differs. Back it up before using --force." >&2
    exit 1
fi
mkdir -p "$(dirname "$hook")"
install -m 755 tools/ci/pre-push "$hook"
