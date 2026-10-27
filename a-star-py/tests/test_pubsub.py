import support
from rosbridge_client import Rosbridge


def is_publish(topic):
    return lambda message: message.get("op") == "publish" and message.get("topic") == topic


def test_publish_reaches_every_subscriber_of_only_that_topic():
    topic = support.unique("fanout")
    other = support.unique("elsewhere")
    listeners = [Rosbridge() for _ in range(5)]
    bystander = Rosbridge()
    try:
        for listener in listeners:
            listener.subscribe(topic, "std_msgs/String")
        bystander.subscribe(other, "std_msgs/String")
        with Rosbridge() as talker:
            talker.advertise(topic, "std_msgs/String")
            for index in range(50):
                talker.publish(topic, {"data": index})
            for listener in listeners:
                received = [listener.next_message(topic)["data"] for _ in range(50)]
                assert received == list(range(50)), received
            assert support.nothing_arrives(bystander, is_publish(topic))
    finally:
        for client in listeners + [bystander]:
            client.close()


def test_publish_requires_current_advertisement():
    topic = support.unique("guarded")
    with Rosbridge() as listener, Rosbridge() as talker:
        listener.subscribe(topic, "std_msgs/String")
        talker.publish(topic, {"data": "never advertised"})
        refusal = talker.wait_for(lambda message: message.get("op") == "status")
        assert refusal["level"] == "error", refusal
        assert support.nothing_arrives(listener, is_publish(topic))
        talker.advertise(topic, "std_msgs/String")
        talker.publish(topic, {"data": "advertised"})
        assert listener.next_message(topic) == {"data": "advertised"}
        talker.send({"op": "unadvertise", "topic": topic})
        talker.publish(topic, {"data": "after unadvertise"})
        assert support.nothing_arrives(listener, is_publish(topic))
        with Rosbridge() as other:
            other.publish(topic, {"data": "someone else"})
            assert support.nothing_arrives(listener, is_publish(topic))


def test_unsubscribe_stops_delivery():
    topic = support.unique("chatter")
    with Rosbridge() as listener, Rosbridge() as talker:
        listener.subscribe(topic, "std_msgs/String")
        talker.advertise(topic, "std_msgs/String")
        talker.publish(topic, {"data": 1})
        assert listener.next_message(topic) == {"data": 1}
        listener.send({"op": "unsubscribe", "topic": topic})
        listener.call_service("/heapify", {"values": []})
        talker.publish(topic, {"data": 2})
        assert support.nothing_arrives(listener, is_publish(topic))
        with Rosbridge() as doomed:
            doomed.subscribe(topic, "std_msgs/String")
        with Rosbridge() as survivor:
            survivor.subscribe(topic, "std_msgs/String")
            talker.publish(topic, {"data": 3})
            assert survivor.next_message(topic) == {"data": 3}


def test_malformed_unknown_and_blank_lines_keep_connection_usable():
    with Rosbridge() as ros:
        ros.sock.sendall("{not valid json至all\n".encode("utf-8"))
        garbage = ros.wait_for(lambda message: message.get("op") == "status")
        ros.send({"op": "frobnicate", "id": "odd-op"})
        unknown = ros.wait_for(lambda message: message.get("op") == "status")
        ros.sock.sendall(b"\n   \n")
        reply = ros.call_service("/heapify", {"values": [2, 1]})
        ros.send({"op": "advertise_service", "service": support.unique("custom"), "type": "x", "id": "adv"})
        advertised = ros.wait_for(lambda message: message.get("op") == "status" and message.get("id") == "adv")
        missing = ros.call_service(support.unique("never_advertised"), {})
    assert garbage["level"] == "error", garbage
    assert unknown["level"] == "error" and unknown["id"] == "odd-op", unknown
    assert reply["result"] is True and reply["values"]["heap"] == [1, 2], reply
    assert advertised["level"] == "info", advertised
    assert missing["result"] is False and "unknown service" in missing["status"], missing
