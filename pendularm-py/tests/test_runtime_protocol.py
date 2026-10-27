import os

from rosbridge_client import Rosbridge


def test_gateway_routes_topics_and_reports_errors():
    topic = "/chatter_{}".format(os.getpid())
    with Rosbridge() as listener, Rosbridge() as talker:
        listener.subscribe(topic, "std_msgs/String")
        talker.publish(topic, {"data": "unadvertised"})
        refused = talker.wait_for(lambda message: message.get("op") == "status")
        talker.advertise(topic, "std_msgs/String")
        talker.publish(topic, {"data": "hello"})
        received = listener.next_message(topic)
        talker.sock.sendall(b"{broken\n")
        broken = talker.wait_for(lambda message: message.get("op") == "status")
        talker.send({"op": "frobnicate"})
        unknown = talker.wait_for(lambda message: message.get("op") == "status")
        missing = talker.call_service("/does_not_exist", {})
        alive = talker.call_service("/arm_sim/pause", {})
    assert refused["level"] == "error", refused
    assert received == {"data": "hello"}, received
    assert broken["level"] == "error" and unknown["level"] == "error", (broken, unknown)
    assert missing["result"] is False and "unknown service" in missing["status"], missing
    assert alive["result"] is True and "paused" in alive["values"], alive
