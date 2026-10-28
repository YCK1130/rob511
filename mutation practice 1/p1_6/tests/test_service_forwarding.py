import threading
import time

import support
from rosbridge_client import Rosbridge


def advertise_service(ros, service):
    ros.send({"op": "advertise_service", "service": service, "type": "x", "id": "advertise"})
    ros.wait_for(lambda message: message.get("op") == "status" and message.get("id") == "advertise")


def next_call(provider, timeout=5.0):
    return provider.wait_for(lambda message: message.get("op") == "call_service", timeout)


def answer(provider, call, values):
    provider.send({
        "op": "service_response",
        "service": call["service"],
        "id": call["id"],
        "values": values,
        "result": True,
        "status": "",
    })


def test_forwarded_calls_return_to_their_own_callers():
    service = support.unique("echo")
    callers = 12
    with Rosbridge() as provider:
        advertise_service(provider, service)
        replies = {}

        def call(index):
            with Rosbridge() as caller:
                replies[index] = caller.call_service(service, {"who": index})

        threads = [threading.Thread(target=call, args=(index,)) for index in range(callers)]
        for thread in threads:
            thread.start()
        forwarded_ids = []
        for _ in range(callers):
            forwarded = next_call(provider)
            forwarded_ids.append(forwarded["id"])
            answer(provider, forwarded, forwarded["args"])
        for thread in threads:
            thread.join(10)
    assert len(set(forwarded_ids)) == callers, forwarded_ids
    for index in range(callers):
        reply = replies[index]
        assert reply["result"] is True and reply["values"] == {"who": index}, reply
        assert reply["service"] == service, reply
        assert reply["id"] not in forwarded_ids, reply


def test_missing_or_vanished_provider_fails_cleanly():
    service = support.unique("vanishing")
    with Rosbridge() as caller:
        with Rosbridge() as provider:
            advertise_service(provider, service)
            provider.send({"op": "unadvertise_service", "service": service})
            provider.call_service("/heapify", {"values": []})
            unadvertised = caller.call_service(service, {})
            advertise_service(provider, service)
        time.sleep(0.2)
        gone = caller.call_service(service, {})
        with Rosbridge() as provider:
            advertise_service(provider, service)
            caller.send({"op": "call_service", "service": service, "id": "pending", "args": {}})
            next_call(provider)
        started = time.monotonic()
        failed = caller.wait_for(lambda message: message.get("id") == "pending")
        elapsed = time.monotonic() - started
    assert unadvertised["result"] is False, unadvertised
    assert gone["result"] is False and "unknown service" in gone["status"], gone
    assert failed["result"] is False and failed["status"] == "provider node disconnected", failed
    assert elapsed < 0.5, elapsed


def test_unresponsive_or_self_provider_times_out_boundedly():
    silent = support.unique("never_replies")
    loop = support.unique("self_referential")
    with Rosbridge() as provider, Rosbridge() as caller:
        advertise_service(provider, silent)
        started = time.monotonic()
        reply = caller.call_service(silent, {})
        silent_elapsed = time.monotonic() - started
    with Rosbridge() as ros:
        advertise_service(ros, loop)
        started = time.monotonic()
        ros.send({"op": "call_service", "service": loop, "id": "self", "args": {}})
        forwarded = next_call(ros)
        own = ros.wait_for(lambda message: message.get("id") == "self")
        self_elapsed = time.monotonic() - started
    assert reply["result"] is False and silent_elapsed < 2.0, (reply, silent_elapsed)
    assert forwarded["service"] == loop, forwarded
    assert own["op"] == "service_response" and own["result"] is False and self_elapsed < 2.0, (own, self_elapsed)


def test_service_response_from_other_connection_is_ignored():
    service = support.unique("guarded_service")
    with Rosbridge() as provider, Rosbridge() as caller, Rosbridge() as impostor:
        advertise_service(provider, service)
        caller.send({"op": "call_service", "service": service, "id": "caller-id", "args": {"data": 1}})
        forwarded = next_call(provider)
        assert forwarded["id"] != "caller-id", forwarded
        answer(impostor, forwarded, {"spoofed": True})
        time.sleep(0.15)
        answer(provider, forwarded, {"spoofed": False})
        reply = caller.wait_for(lambda message: message.get("id") == "caller-id")
    assert reply["values"] == {"spoofed": False}, reply
