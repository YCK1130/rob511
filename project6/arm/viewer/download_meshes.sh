#!/usr/bin/env bash

set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
meshes="$here/web/meshes/interbotix_xsarm_descriptions"
source_path=interbotix_ros_xsarms/interbotix_xsarm_descriptions/meshes/rx200_meshes
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

git clone -q --filter=blob:none --no-checkout https://github.com/Interbotix/interbotix_ros_manipulators.git "$tmp/interbotix"
git -C "$tmp/interbotix" sparse-checkout set "$source_path"
git -C "$tmp/interbotix" checkout -q 0bb2b0e6d0e619bff02cf74dbd5af5681dcf80c9

mkdir -p "$meshes/meshes/rx200_meshes"
cp "$tmp/interbotix/$source_path"/*.stl "$meshes/meshes/rx200_meshes/"
cp "$tmp/interbotix/LICENSE" "$meshes/LICENSE"

echo "RX200 meshes ready in $meshes"
