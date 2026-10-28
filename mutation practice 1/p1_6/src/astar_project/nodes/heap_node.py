import threading

from astar_project import heap
from astar_project.lib import wire
from astar_project.lib.client import NodeClient, service_response_message
from astar_project.services import err, ok

HEARTBEAT_TIMEOUT = 1.0
SERVICE_TIMEOUT = 10.0


def _numbers(values):
    if any(wire.number(value) is None for value in values):
        return None
    return list(values)


def heapify(args):
    values = wire.array(wire.field(args, "values"))
    if values is None:
        return err("missing 'values' array")
    numbers = _numbers(values)
    if numbers is None:
        return err("'values' must be an array of numbers")
    return ok({"heap": heap.heapify(numbers)})


def heap_sort(args):
    values = wire.array(wire.field(args, "numbers"))
    if values is None:
        return err("missing 'numbers' array")
    numbers = _numbers(values)
    if numbers is None:
        return err("'numbers' must be an array of numbers")
    return ok({"sorted": heap.heap_sort(numbers)})


HEAP_SERVICES = {
    "/heapify": heapify,
    "/heap_sort": heap_sort,
}


def run(server_address):
    client = NodeClient(server_address, "heap_node", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        for service in HEAP_SERVICES:
            client.advertise_service(service, "x")
        for message in client.messages():
            if wire.text(message.get("op")) != "call_service":
                continue
            service = wire.text(message.get("service"))
            if service not in HEAP_SERVICES:
                continue
            threading.Thread(
                target=answer,
                args=(client, service, message.get("id"), message.get("args", {})),
                name="heap-{}".format(service),
                daemon=True,
            ).start()
    finally:
        client.close()


def answer(client, service, call_id, args):
    outcome = HEAP_SERVICES[service](args)
    client.send(service_response_message(service, call_id, outcome))
