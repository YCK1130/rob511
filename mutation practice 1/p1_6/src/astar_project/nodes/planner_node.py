import threading

from astar_project import services
from astar_project.grid import OccupancyGrid
from astar_project.lib import wire
from astar_project.lib.client import NodeClient, publish_message, service_response_message

MAP_TOPIC = "/map"
HEARTBEAT_TIMEOUT = 1.0
SERVICE_TIMEOUT = 10.0


class MapHolder:
    def __init__(self):
        self._lock = threading.Lock()
        self._grid = None

    def replace(self, payload):
        grid = OccupancyGrid.from_message(payload)
        with self._lock:
            self._grid = grid

    def current(self):
        with self._lock:
            return self._grid


def run(server_address):
    client = NodeClient(server_address, "planner_node", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.subscribe(MAP_TOPIC, "nav_msgs/OccupancyGrid")
        client.advertise_topic(services.PATH_TOPIC, "x")
        for service in services.PLANNER_SERVICES:
            client.advertise_service(service, "nav_msgs/GetPlan")

        maps = MapHolder()
        for message in client.messages():
            op = wire.text(message.get("op"))
            if op == "publish" and message.get("topic") == MAP_TOPIC and "msg" in message:
                maps.replace(message["msg"])
            elif op == "call_service":
                service = wire.text(message.get("service"))
                if service not in services.PLANNER_SERVICES:
                    continue
                threading.Thread(
                    target=answer,
                    args=(client, service, message.get("id"), message.get("args", {}), maps.current()),
                    name="planner-{}".format(service),
                    daemon=True,
                ).start()
    finally:
        client.close()


def answer(client, service, call_id, args, grid):
    outcome = services.dispatch(service, args, grid)
    if outcome.publish is not None:
        client.send(publish_message(*outcome.publish))
    client.send(service_response_message(service, call_id, outcome))
