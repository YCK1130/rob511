import support

WRIST = {"joint_state": support.joint_state({}), "endeffector_frame": "tip"}


def test_param_server_stores_values_exactly_and_counts_versions_per_name():
    with support.connect() as ros:
        first = ros.call_service(support.SET_PARAM, {"name": "ik_test_value", "value": {"nested": [1, None, "<robot>"]}})
        second = ros.call_service(support.SET_PARAM, {"name": "ik_test_value", "value": [2.5]})
        got = ros.call_service(support.GET_PARAM, {"name": "ik_test_value"})
        missing = ros.call_service(support.GET_PARAM, {"name": "ik_test_never_set"})
        nameless = ros.call_service(support.SET_PARAM, {"value": 1})
    assert second["values"]["version"] == first["values"]["version"] + 1, (first, second)
    assert got["result"] is True and got["values"] == {"value": [2.5], "version": second["values"]["version"]}, got
    assert missing["result"] is False and missing["status"] and missing["values"] == {"value": None, "version": 0}, missing
    assert nameless["result"] is False and nameless["status"], nameless


def test_invalid_description_is_rejected_with_its_version_until_a_valid_one_arrives():
    with support.connect() as ros:
        support.load(ros, support.TWO_LINK, "tip")
        for broken in ["<robot><link name='a'/>", 42, "<robot><link name='a'/><link name='b'/></robot>"]:
            version = support.set_description(ros, broken)
            reply = support.call_for_version(ros, support.JACOBIAN, WRIST, version)
            assert reply["result"] is False and reply["status"], reply
            assert reply["values"]["description_version"] == version, reply
        version = support.set_description(ros, support.TWO_LINK)
        reply = support.call_for_version(ros, support.JACOBIAN, WRIST, version)
    assert reply["result"] is True and reply["values"]["description_version"] == version, reply


def test_bad_requests_are_rejected_and_the_service_keeps_answering():
    bad_requests = [
        {"joint_state": support.joint_state({}), "endeffector_frame": "no_such_link"},
        {"joint_state": {"name": ["shoulder", "elbow"], "position": [0.1]}, "endeffector_frame": "tip"},
        {"joint_state": {"name": ["shoulder"], "position": ["0.1"]}, "endeffector_frame": "tip"},
        {"joint_state": {"name": ["shoulder"], "position": [True]}, "endeffector_frame": "tip"},
    ]
    with support.connect() as ros:
        version = support.load(ros, support.TWO_LINK, "tip")
        for service in (support.JACOBIAN, support.STEP, support.SOLVE):
            for args in bad_requests:
                reply = ros.call_service(service, args)
                assert reply["result"] is False and reply["status"], (service, args, reply)
                assert reply["values"]["description_version"] >= version, reply
        ignored = {"joint_state": {"name": ["ghost", "tip_mount", "elbow"], "position": ["x", None, 1]}, "endeffector_frame": "tip"}
        reply = ros.call_service(support.JACOBIAN, ignored)
    assert reply["result"] is True, reply
    assert support.close(reply["values"]["jacobian"][1], [-0.8414709848, 0.5403023059, 0, 0, 0, 1]), reply
