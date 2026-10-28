import json
import socket
import sys
from pathlib import Path

from astar_project.lib import wire
from astar_project.lib.transport import GATEWAY

MAP_FILE = Path(__file__).resolve().parent.parent / "maps" / "student_map.json"


def main():
    grid = json.loads(MAP_FILE.read_text(encoding="utf-8"))
    try:
        sock = socket.create_connection(GATEWAY, timeout=5)
    except OSError as error:
        print("failed to connect to {}:{}: {}".format(GATEWAY[0], GATEWAY[1], error), file=sys.stderr)
        return 1
    with sock:
        for message in (
            {"op": "advertise", "topic": "/map", "type": "nav_msgs/OccupancyGrid"},
            {"op": "publish", "topic": "/map", "msg": grid},
        ):
            sock.sendall(wire.encode(message).encode("utf-8") + b"\n")
    print("published {} to /map".format(MAP_FILE.name), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
