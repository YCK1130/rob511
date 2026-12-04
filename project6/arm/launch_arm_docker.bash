#!/usr/bin/env bash

set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
robot_host="${1:-${RX200_HOST:-}}"
robot_port="${2:-${RX200_PORT:-9090}}"
gateway_host=127.0.0.1
gateway_port=9095

usage() {
	echo "usage: $0 [--sim] [rx200-host [rx200-port]]"
	echo "  starts the FK runtime, rosbridge_robot_client, and the viewer on http://127.0.0.1:8089/"
	echo "  rx200-host/rx200-port (or RX200_HOST/RX200_PORT) preset the robot's rosbridge address; port defaults to 9090"
	echo "  --sim runs the simulated arm (joint_state_publisher) instead of connecting to a robot"
}

target=arm
case "${1:-}" in
	-h|--help) usage; exit 0 ;;
	--sim) target=demo; shift; robot_host=""; robot_port=9090 ;;
esac
if [ -n "$robot_host" ] && ! [[ "$robot_host" =~ ^[A-Za-z0-9._:-]+$ ]]; then
	echo "error: '$robot_host' is not an IP address or domain name" >&2
	exit 1
fi
if ! [[ "$robot_port" =~ ^[0-9]+$ ]] || [ "$robot_port" -lt 1 ] || [ "$robot_port" -gt 65535 ]; then
	echo "error: rosbridge port must be from 1 to 65535" >&2
	exit 1
fi

make -C "$here" --no-print-directory build viewer-build

trap 'trap - EXIT INT TERM; kill 0 2>/dev/null' EXIT INT TERM
make -C "$here" --no-print-directory "$target" &
(cd "$here" && exec ./viewer/bridge/target/release/urdf-viewer-bridge) &

set_external_robot() {
	local request="{\"op\":\"call_service\",\"service\":\"/param_server/set_param\",\"id\":\"launch_arm\",\"args\":{\"name\":\"external_robot\",\"value\":{\"host\":\"$1\",\"port\":$2}}}"
	local reply
	for _ in $(seq 1 50); do
		if { exec 3<>"/dev/tcp/$gateway_host/$gateway_port"; } 2>/dev/null; then
			printf '%s\n' "$request" >&3
			while IFS= read -r -t 2 -u 3 reply; do
				case "$reply" in *'"id":"launch_arm"'*'"result":true'*) exec 3<&-; return 0 ;; esac
			done
			exec 3<&-
		fi
		sleep 0.2
	done
	return 1
}

if [ -n "$robot_host" ]; then
	if set_external_robot "$robot_host" "$robot_port"; then
		echo "external_robot set to ws://$robot_host:$robot_port"
	else
		echo "warning: could not set external_robot; enter the address in the page instead" >&2
	fi
fi

echo "RX200 console: http://127.0.0.1:8089/"
echo "FK gateway:   tcp://$gateway_host:$gateway_port"
wait
