import threading

from motion_planning.lib.client import HEARTBEAT_TIMEOUT, Call, NodeClient, inbound
from motion_planning.nodes.path_planner_2d_node.services import PLAN_PATH_2D, plan_path_2d

PLAN_TIMEOUT = 60.0


def run(server_address):
    client = NodeClient(server_address, "path_planner_2d", HEARTBEAT_TIMEOUT, PLAN_TIMEOUT)
    try:
        client.advertise_service(PLAN_PATH_2D, "planning/PlanPath2D")
        for message in client.messages():
            event = inbound(message)
            if isinstance(event, Call) and event.service == PLAN_PATH_2D:
                threading.Thread(target=answer, args=(client, event), daemon=True).start()
    finally:
        client.close()


def answer(client, event):
    client.respond(event.service, event.call_id, plan_path_2d(event.args))
