from motion_planning.lib.client import CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, Call, NodeClient, inbound
from motion_planning.lib.errors import Rejected
from motion_planning.nodes.param_server_node.services import GET_PARAM, GET_PARAM_VERSION, SET_PARAM, ParamStore, get_request, parse_version


def run(server_address):
    client = NodeClient(server_address, "param_server", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_service(SET_PARAM, "param_server/SetParam")
        client.advertise_service(GET_PARAM, "param_server/GetParam")
        client.advertise_service(GET_PARAM_VERSION, "param_server/GetParamVersion")
        store = ParamStore()
        for message in client.messages():
            event = inbound(message)
            if not isinstance(event, Call):
                continue
            outcome = store.handle(event.service, event.args)
            if outcome is not None:
                client.respond(event.service, event.call_id, outcome)
    finally:
        client.close()


def get_param_version(client, name):
    values = client.call_service(GET_PARAM_VERSION, get_request(name), CALL_TIMEOUT)
    version = parse_version(values)
    if version is None:
        raise Rejected("{} returned no version".format(GET_PARAM_VERSION))
    return version


def get_param(client, name):
    values = client.call_service(GET_PARAM, get_request(name), CALL_TIMEOUT)
    version = parse_version(values)
    if version is None:
        raise Rejected("{} returned no version".format(GET_PARAM))
    return values.get("value"), version
