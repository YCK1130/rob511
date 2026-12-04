#!/usr/bin/env bash

set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
parent="$(dirname "$here")"
name="$(basename "$here")"

check=1
out=""
for arg in "$@"; do
	case "$arg" in
		--no-check) check=0 ;;
		-h|--help) echo "usage: $0 [--no-check] [out.tar.gz]"; exit 0 ;;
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

COPYFILE_DISABLE=1 tar -czf "$out" -C "$parent" \
	--exclude="$name/target" \
	--exclude="$name/viewer" \
	--exclude="$name/robots" \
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
