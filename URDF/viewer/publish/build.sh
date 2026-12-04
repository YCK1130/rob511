#!/usr/bin/env bash

set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
viewer="$(dirname "$here")"
project="$(dirname "$viewer")"
dist="$here/dist"
cache="$here/.cache"

audio_in="${AUDIO:-$viewer/web/audio/rickroll_10s.mp3}"
choreography="${CHOREOGRAPHY:-$viewer/choreography/rickroll_10s_aloha.json}"
urdf="$project/robots/aloha/aloha.urdf"
three_version="0.160.0"
three_sha512="0cb53c95cd333483e433bac7e7f7b52acd59f2d582191aba83c98fa30743269c35085049314ed4a098c2e8f79f5d6ef3fff4929746f6f860b0d782c1fae0e19e"

record=1
for arg in "$@"; do
	case "$arg" in
		--reuse-motion) record=0 ;;
		-h|--help) echo "usage: $0 [--reuse-motion]"; exit 0 ;;
		*) echo "error: unknown option '$arg'" >&2; exit 1 ;;
	esac
done

for file in "$audio_in" "$choreography" "$urdf"; do
	[ -f "$file" ] || { echo "error: missing $file" >&2; exit 1; }
done

mkdir -p "$cache"
tarball="$cache/three-$three_version.tgz"
[ -f "$tarball" ] || curl -sSfL -o "$tarball" "https://registry.npmjs.org/three/-/three-$three_version.tgz"
actual="$(shasum -a 512 "$tarball" | cut -d' ' -f1)"
[ "$actual" = "$three_sha512" ] || { echo "error: three-$three_version.tgz checksum mismatch" >&2; rm -f "$tarball"; exit 1; }

motion_keep=""
if [ "$record" = 0 ]; then
	[ -f "$dist/data/motion.json" ] || { echo "error: no motion to reuse; run without --reuse-motion" >&2; exit 1; }
	motion_keep="$(mktemp)"
	cp "$dist/data/motion.json" "$motion_keep"
fi

rm -rf "$dist"
mkdir -p "$dist/js" "$dist/fonts" "$dist/vendor/three/addons/controls" "$dist/vendor/three/addons/loaders" "$dist/robots" "$dist/audio" "$dist/data" "$dist/meshes"

unpack="$(mktemp -d)"
trap 'rm -rf "$unpack"' EXIT
tar -xzf "$tarball" -C "$unpack" package/build/three.module.js package/LICENSE \
	package/examples/jsm/controls/OrbitControls.js \
	package/examples/jsm/loaders/STLLoader.js package/examples/jsm/loaders/ColladaLoader.js package/examples/jsm/loaders/TGALoader.js
cp "$unpack/package/build/three.module.js" "$unpack/package/LICENSE" "$dist/vendor/three/"
cp "$unpack/package/examples/jsm/controls/OrbitControls.js" "$dist/vendor/three/addons/controls/"
cp "$unpack"/package/examples/jsm/loaders/{STLLoader,ColladaLoader,TGALoader}.js "$dist/vendor/three/addons/loaders/"

cp "$here/site/style.css" "$here/site/favicon.svg" "$dist/"
cp "$here"/site/fonts/*.woff2 "$dist/fonts/"
cp "$here/site/js/main.js" "$viewer/web/js/robot-view.js" "$dist/js/"
cp "$urdf" "$dist/robots/aloha.urdf"
cp "$project/robots/aloha/LICENSE.md" "$dist/robots/LICENSE.md"

grep -o 'package://[^"]*' "$urdf" | sort -u | while read -r uri; do
	relative="${uri#package://}"
	mkdir -p "$dist/meshes/$(dirname "$relative")"
	cp "$viewer/web/meshes/$relative" "$dist/meshes/$relative"
done
cp "$viewer/web/meshes/interbotix_xsarm_descriptions/LICENSE" "$dist/meshes/interbotix_xsarm_descriptions/LICENSE"

ffmpeg -v error -y -i "$audio_in" -map 0:a -map_metadata -1 -map_chapters -1 -c:a copy "$dist/audio/song.mp3"
duration="$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$dist/audio/song.mp3")"

if [ "$record" = 1 ]; then
	python3 -I "$here/record.py" "$urdf" "$choreography" "$duration" "$dist/data/motion.json"
else
	mv "$motion_keep" "$dist/data/motion.json"
fi

importmap='{"imports":{"three":"./vendor/three/three.module.js","three/addons/":"./vendor/three/addons/"}}'
importmap_hash="$(printf '%s' "$importmap" | openssl dgst -sha256 -binary | openssl base64 -A)"
csp="default-src 'none'; script-src 'self' 'sha256-$importmap_hash'; style-src 'self'; font-src 'self'; img-src 'self' data: blob:; media-src 'self'; connect-src 'self'; base-uri 'none'; form-action 'none'; object-src 'none'; worker-src 'none'; manifest-src 'none'"
python3 -I - "$here/site/index.html" "$dist/index.html" "$importmap" "$csp" <<'PY'
import sys
source, target, importmap, csp = sys.argv[1:5]
text = open(source).read().replace("__IMPORTMAP__", importmap).replace("__CSP__", csp)
open(target, "w").write(text)
PY

cat > "$dist/_headers" <<HEADERS
/*
  Content-Security-Policy: $csp
  X-Content-Type-Options: nosniff
  Referrer-Policy: no-referrer
  Permissions-Policy: camera=(), microphone=(), geolocation=(), payment=(), usb=()
  Cross-Origin-Opener-Policy: same-origin
HEADERS
touch "$dist/.nojekyll"

if grep -rIlE '127\.0\.0\.1|localhost|ws://|/Users/|:9095|:8088|:8089' "$dist" --exclude-dir=vendor; then
	echo "error: dist mentions a local address or path (files above)" >&2
	exit 1
fi

echo "built $dist ($(du -sh "$dist" | cut -f1))"
find "$dist" -type f | sed "s|$dist/||" | sort
