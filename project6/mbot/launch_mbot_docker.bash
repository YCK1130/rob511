#!/usr/bin/env bash

set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mbot_host="${1:-${MBOT_HOST:-}}"
mbot_port="${2:-${MBOT_PORT:-5005}}"
gateway_host=127.0.0.1
gateway_port=9095

usage() {
	echo "usage: $0 [mbot-host [mbot-port]]"
	echo "  starts the FK runtime, mbot_bridge_client, and the viewer on http://127.0.0.1:8089/"
	echo "  mbot-host/mbot-port (or MBOT_HOST/MBOT_PORT) preset the MBot Bridge address; port defaults to 5005"
}

case "${1:-}" in -h|--help) usage; exit 0 ;; esac
if [ -n "$mbot_host" ] && ! [[ "$mbot_host" =~ ^[A-Za-z0-9._:-]+$ ]]; then
	echo "error: '$mbot_host' is not an IP address or domain name" >&2
	exit 1
fi
if ! [[ "$mbot_port" =~ ^[0-9]+$ ]] || [ "$mbot_port" -lt 1 ] || [ "$mbot_port" -gt 65535 ]; then
	echo "error: MBot Bridge port must be from 1 to 65535" >&2
	exit 1
fi

make -C "$here" --no-print-directory build viewer-build

trap 'trap - EXIT INT TERM; kill 0 2>/dev/null' EXIT INT TERM
make -C "$here" --no-print-directory mbot &
(cd "$here" && exec ./viewer/bridge/target/release/urdf-viewer-bridge) &

set_external_robot() {
	local request="{\"op\":\"call_service\",\"service\":\"/param_server/set_param\",\"id\":\"launch_mbot\",\"args\":{\"name\":\"external_robot\",\"value\":{\"host\":\"$1\",\"port\":$2}}}"
	local reply
	for _ in $(seq 1 50); do
		if { exec 3<>"/dev/tcp/$gateway_host/$gateway_port"; } 2>/dev/null; then
			printf '%s\n' "$request" >&3
			while IFS= read -r -t 2 -u 3 reply; do
				case "$reply" in *'"id":"launch_mbot"'*'"result":true'*) exec 3<&-; return 0 ;; esac
			done
			exec 3<&-
		fi
		sleep 0.2
	done
	return 1
}

if [ -n "$mbot_host" ]; then
	if set_external_robot "$mbot_host" "$mbot_port"; then
		echo "external_robot set to ws://$mbot_host:$mbot_port"
	else
		echo "warning: could not set external_robot; enter the address in the page instead" >&2
	fi
fi

echo "MBot console: http://127.0.0.1:8089/"
echo "FK gateway:   tcp://$gateway_host:$gateway_port"
wait
