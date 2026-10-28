from pendularm.lib.client import CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, Call, NodeClient, inbound
from pendularm.lib.errors import Rejected
from pendularm.lib.services import err
from pendularm.nodes.arm_sim_node.node import fetch_link_lengths
from pendularm.nodes.ik_node import services


def run(server_address):
    client = NodeClient(server_address, "ik", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_service(services.SOLVE, "pendularm/IkSolve")
        for message in client.messages():
            event = inbound(message)
            if not isinstance(event, Call) or event.service != services.SOLVE:
                continue
            try:
                outcome = services.handle(fetch_link_lengths(client), event.args)
            except Rejected as error:
                outcome = err(error)
            client.respond(services.SOLVE, event.call_id, outcome)
    finally:
        client.close()


def solve(client, x, y, phi=None):
    values = client.call_service(services.SOLVE, services.solve_request(x, y, phi), CALL_TIMEOUT)
    solution = services.parse_solution(values)
    if solution is None:
        raise Rejected("/ik/solve returned no positions")
    return solution
