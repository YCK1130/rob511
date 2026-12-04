#!/usr/bin/env bash
set -euo pipefail

src_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
output="$src_dir/submission.tar.gz"

if [[ ! -f "$src_dir/Makefile" ]]; then
    echo "error: $src_dir has no Makefile" >&2
    exit 1
fi

entries=()
while IFS= read -r entry; do
    entries+=("$entry")
done < <(
    shopt -s dotglob nullglob
    for path in "$src_dir"/*; do
        name="$(basename "$path")"
        case "$name" in
            .git|.gitignore|.vscode|.DS_Store|target|parity|make_submission.sh|submission*.tar.gz) ;;
            *) printf '%s\n' "$name" ;;
        esac
    done | sort
)

rm -f "$output"
COPYFILE_DISABLE=1 tar --exclude-vcs \
    --exclude='.build' --exclude='__pycache__' --exclude='*.pyc' --exclude='*.pyo' \
    --exclude='.DS_Store' \
    -C "$src_dir" -czf "$output" "${entries[@]}"

listing="$(tar -tzf "$output" | sed 's#^\./##')"
if ! grep -qx 'Makefile' <<<"$listing"; then
    echo "error: produced archive has no top-level Makefile" >&2
    rm -f "$output"
    exit 1
fi

check_dir="$(mktemp -d)"
trap 'rm -rf "$check_dir"' EXIT
tar -xzf "$output" -C "$check_dir"
if ! make -C "$check_dir" build >"$check_dir/build.log" 2>&1; then
    cat "$check_dir/build.log" >&2
    echo "error: the archive does not build" >&2
    exit 1
fi

echo "wrote $output ($(du -h "$output" | cut -f1)) from $(basename "$src_dir")"
