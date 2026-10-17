#!/usr/bin/env bash

set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
meshes="$here/web/meshes"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

sparse_clone() {
	local url="$1" commit="$2" path="$3" dir="$4"
	git clone -q --filter=blob:none --no-checkout "$url" "$dir"
	git -C "$dir" sparse-checkout set "$path"
	git -C "$dir" checkout -q "$commit"
}

sparse_clone https://github.com/fetchrobotics/fetch_ros.git \
	d22b98f6c21577895f4d2e3a8bd54e329083732b fetch_description/meshes "$tmp/fetch_ros"
mkdir -p "$meshes/fetch_description/meshes"
find "$tmp/fetch_ros/fetch_description/meshes" -type f ! -name '*_collision.STL' -exec cp {} "$meshes/fetch_description/meshes/" \;
cp "$here/../robots/fetch/LICENSE.md" "$meshes/fetch_description/LICENSE.md"

sparse_clone https://github.com/Interbotix/interbotix_ros_manipulators.git \
	0bb2b0e6d0e619bff02cf74dbd5af5681dcf80c9 interbotix_ros_xsarms/interbotix_xsarm_descriptions/meshes/vx300s_meshes "$tmp/interbotix"
mkdir -p "$meshes/interbotix_xsarm_descriptions/meshes/vx300s_meshes"
cp "$tmp"/interbotix/interbotix_ros_xsarms/interbotix_xsarm_descriptions/meshes/vx300s_meshes/*.stl "$meshes/interbotix_xsarm_descriptions/meshes/vx300s_meshes/"
cp "$tmp/interbotix/LICENSE" "$meshes/interbotix_xsarm_descriptions/LICENSE"

echo "meshes ready in $meshes"
