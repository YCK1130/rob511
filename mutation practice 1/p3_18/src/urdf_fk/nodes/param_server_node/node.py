from urdf_fk.lib.client import CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, Call, NodeClient, inbound
from urdf_fk.lib.errors import Rejected
from urdf_fk.nodes.param_server_node.services import GET_PARAM, SET_PARAM, ParamStore, get_request, parse_version, set_request


def run(server_address):
    client = NodeClient(server_address, "param_server", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_service(SET_PARAM, "param_server/SetParam")
        client.advertise_service(GET_PARAM, "param_server/GetParam")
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


def set_param(client, name, value):
    values = client.call_service(SET_PARAM, set_request(name, value), CALL_TIMEOUT)
    version = parse_version(values)
    if version is None:
        raise Rejected("{} returned no version".format(SET_PARAM))
    return version


def get_param(client, name):
    values = client.call_service(GET_PARAM, get_request(name), CALL_TIMEOUT)
    version = parse_version(values)
    if version is None:
        raise Rejected("{} returned no version".format(GET_PARAM))
    return values.get("value"), version
