#!/usr/bin/env bash
# Pack pendularm/ into a submission tarball with a single `pendularm/` root,
# stripping build artifacts, editor cruft, and the standalone
# pendulum-visualizer (not part of the graded submission).
#
# Usage:
#   ./make_submission.sh                     # writes ./submission.tar.gz
#   ./make_submission.sh out.tar.gz          # custom output path
#   ./make_submission.sh --no-check          # skip the clean-build check
#
# By default the tarball is extracted into a temp dir and built with
# `make build` (cargo --locked --offline) to confirm it builds as shipped.

set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
parent="$(dirname "$here")"
name="$(basename "$here")"

check=1
out=""
for arg in "$@"; do
	case "$arg" in
		--no-check) check=0 ;;
		-h|--help) sed -n '2,12p' "$0"; exit 0 ;;
		-*) echo "error: unknown option '$arg'" >&2; exit 1 ;;
		*) out="$arg" ;;
	esac
done
out="${out:-$here/submission.tar.gz}"
case "$out" in /*) ;; *) out="$PWD/$out" ;; esac

if [ ! -f "$here/Makefile" ]; then
	echo "error: '$here/Makefile' not found -- the grader requires a top-level Makefile" >&2
	exit 1
fi

# COPYFILE_DISABLE stops macOS tar from adding AppleDouble '._*' sidecars.
COPYFILE_DISABLE=1 tar -czf "$out" -C "$parent" \
	--exclude="$name/target" \
	--exclude="$name/pendulum-visualizer" \
	--exclude="$name/.git" \
	--exclude="$name/.vscode" \
	--exclude="$name/.idea" \
	--exclude="$name/submission*.tar.gz" \
	--exclude="$name/make_submission.sh" \
	--exclude='*.DS_Store' \
	"$name"

echo "wrote $out ($(du -h "$out" | cut -f1)) from $name/"

tops="$(tar -tzf "$out" | awk -F/ '{print $1}' | sort -u)"
if [ "$(echo "$tops" | wc -l | tr -d ' ')" != "1" ]; then
	echo "error: archive has multiple top-level entries:" >&2
	echo "$tops" >&2
	exit 1
fi

tar -tzf "$out" | sort

if [ "$check" = 1 ]; then
	tmp="$(mktemp -d)"
	trap 'rm -rf "$tmp"' EXIT
	tar -xzf "$out" -C "$tmp"
	echo "checking clean build in $tmp/$name ..."
	if make -C "$tmp/$name" build >"$tmp/build.log" 2>&1; then
		echo "build OK"
	else
		cat "$tmp/build.log" >&2
		echo "error: submission does not build from the tarball" >&2
		exit 1
	fi
fi
