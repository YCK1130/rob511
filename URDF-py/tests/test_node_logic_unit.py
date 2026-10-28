import math
import os
import shutil
import tempfile

import support
from urdf_fk.fsm import Fsm, FsmDocument
from urdf_fk.kinematics import Edge
from urdf_fk.lib import wire
from urdf_fk.lib.errors import Rejected
from urdf_fk.msgs import Stamp, parse_joint_state, parse_joint_trajectory, parse_tf, pose_message, tf_message
from urdf_fk.nodes.finite_state_machine_node.services import (
    FIRE_TRANSITION, GET_LOGIC, LIST_SAVED, LOAD_FROM_FILE, SAVE_TO_FILE, SET_RUNNING, UPDATE_LOGIC, FsmNode,
)
from urdf_fk.nodes.joint_state_publisher_node.services import RESET, JointStatePublisher
from urdf_fk.nodes.param_server_node.services import GET_PARAM, SET_PARAM, ParamStore, parse_version
from urdf_fk.nodes.robot_state_publisher_node.services import RobotState, parse_description
from urdf_fk.nodes.robot_world_state_publisher_node.services import WorldState
from urdf_fk.servo import SERVO_GAIN, Servo
from urdf_fk.transform import Quat, Transform, Vec3
from urdf_fk.urdf import parse_robot

SERVO_ARM = '''<robot><link name="base"/><link name="a"/><link name="b"/><link name="c"/>
    <joint name="lift" type="revolute"><parent link="base"/><child link="a"/><axis xyz="0 1 0"/><limit lower="-1" upper="2"/></joint>
    <joint name="spin" type="continuous"><parent link="a"/><child link="b"/></joint>
    <joint name="mount" type="fixed"><parent link="b"/><child link="c"/></joint></robot>'''

WAVE = '''{"initial_state":"home","states":[
    {"name":"home","target":{"joint_names":["shoulder","elbow"],"positions":[0,0]},"epsilon":0.02,"on_arrival":"to_wave","transitions":[{"name":"to_wave","next_state":"wave"}]},
    {"name":"wave","target":{"joint_names":["shoulder","elbow"],"positions":[0.8,-0.5]},"epsilon":0.02,"on_arrival":"to_home","transitions":[{"name":"to_home","next_state":"home"},{"name":"stay","next_state":"wave"}]}]}'''

NODE_FSM = '''{"initial_state":"home","states":[
    {"name":"home","target":{"joint_names":["j"],"positions":[0]},"epsilon":0.1,"on_arrival":"go","transitions":[{"name":"go","next_state":"up"}]},
    {"name":"up","target":{"joint_names":["j"],"positions":[1]},"epsilon":0.1,"transitions":[{"name":"back","next_state":"home"}]}]}'''


def test_param_store_versions_values_and_names():
    store = ParamStore()
    assert parse_version(store.handle(SET_PARAM, {"name": "a", "value": 1}).values) == 1
    assert parse_version(store.handle(SET_PARAM, {"name": "a", "value": 2}).values) == 2
    assert parse_version(store.handle(SET_PARAM, {"name": "b", "value": 3}).values) == 1
    got = store.handle(GET_PARAM, {"name": "a"})
    assert got.result and got.values == {"value": 2, "version": 2}, got
    for value in ['{"nested":[1,null,"<robot>"]}', "null", '"<not xml"', "[]"]:
        store.handle(SET_PARAM, {"name": "p", "value": support.args(value)})
        assert store.handle(GET_PARAM, {"name": "p"}).values["value"] == support.args(value), value
    store.handle(SET_PARAM, {"name": "missing_value"})
    assert store.handle(GET_PARAM, {"name": "missing_value"}).values["value"] is None
    before = dict(store.entries)
    for bad in ['{"value":1}', '{"name":3,"value":1}', '{"name":null,"value":1}', '{"name":["a"],"value":1}']:
        reply = store.handle(SET_PARAM, support.args(bad))
        assert not reply.result and reply.status, bad
    assert store.entries == before
    missing = store.handle(GET_PARAM, {"name": "robot_description"})
    assert not missing.result and missing.status and wire.encode(missing.values) == '{"value":null,"version":0}'
    assert store.handle("/other", {}) is None


def test_robot_state_and_world_state_publish_the_loaded_tree():
    arm = '''<robot><link name="base"/><link name="tip"/>
        <joint name="spin" type="continuous"><parent link="base"/><child link="tip"/><origin xyz="0 0 1"/><axis xyz="0 0 1"/></joint>
        <link name="flag"/><joint name="mount" type="fixed"><parent link="tip"/><child link="flag"/></joint></robot>'''
    empty = RobotState()
    assert empty.tf_message() is None
    assert wire.encode(empty.status(3, "bad").to_message()) == '{"version":3,"accepted":false,"error":"bad","loaded_version":0,"root_link":""}'
    state = RobotState()
    state.load(4, parse_description(arm))
    stamp, edges = parse_tf(state.tf_message())
    assert stamp == Stamp() and [(edge.parent, edge.child) for edge in edges] == [("base", "tip"), ("tip", "flag")]
    assert state.status(4).to_message() == {"version": 4, "accepted": True, "error": "", "loaded_version": 4, "root_link": "base"}
    refused = state.status(5, "bad xml")
    assert (refused.accepted, refused.loaded_version, refused.root_link) == (False, 4, "base")
    state.apply_joint_states(support.args('{"header":{"stamp":{"sec":9,"nanosec":1}},"name":["spin","mount","ghost"],"position":[3.141592653589793,5,7]}'))
    stamp, edges = parse_tf(state.tf_message())
    assert stamp == Stamp(9.0, 1.0) and abs(edges[0].transform.rotation.w) < 1e-12 and edges[1].transform.rotation.w == 1.0
    state.apply_joint_states(support.args('{"header":{"stamp":{"sec":10,"nanosec":0}},"name":["ghost"],"position":[1]}'))
    assert parse_tf(state.tf_message())[1][0].transform.rotation.w == 1.0, "each message replaces the last"
    for value in [3, None, {}, [""]]:
        try:
            parse_description(value)
            raise AssertionError(value)
        except Rejected:
            pass

    world = WorldState()
    assert world.xform_world_message() is None
    world.apply_tf(tf_message(Stamp(3.0, 4.0), [Edge("mid", "tip", Transform(Vec3(2.0, 0.0, 0.0))), Edge("base", "mid", Transform(Vec3(1.0, 0.0, 0.0)))]))
    message = world.xform_world_message()
    assert [(entry["child_frame_id"], entry["matrix"][12:15]) for entry in message["transforms"]] == [
        ("base", [0.0, 0.0, 0.0]), ("mid", [1.0, 0.0, 0.0]), ("tip", [3.0, 0.0, 0.0])]
    assert wire.encode(message["transforms"][0]["header"]) == '{"stamp":{"sec":3,"nanosec":4},"frame_id":"global_frame"}'
    world.apply_tf(tf_message(Stamp(), [Edge("base", "tip", Transform(Vec3(1.0, 0.0, 0.0)))]))
    world.apply_global_pose(pose_message(Transform(Vec3(5.0, 0.0, 1.0), Quat.from_rpy(0.0, 0.0, math.pi / 2))))
    moved = {entry["child_frame_id"]: entry["matrix"][12:15] for entry in world.xform_world_message()["transforms"]}
    assert list(moved) == ["base", "tip"] and moved["base"] == [5.0, 0.0, 1.0], moved
    assert abs(moved["tip"][0] - 5.0) < 1e-12 and abs(moved["tip"][1] - 1.0) < 1e-12, moved
    world.apply_global_pose({"position": "bad"})
    assert world.xform_world_message()["transforms"][0]["matrix"][12:15] == [5.0, 0.0, 1.0]


def test_servo_and_joint_state_publisher_track_setpoints_within_limits():
    servo = Servo()
    servo.load(parse_robot(SERVO_ARM))
    assert servo.positions() == [("lift", 0.0), ("spin", 0.0)]
    servo.set_targets([("lift", 5.0), ("spin", 10.0)])
    servo.step(0.1, SERVO_GAIN)
    assert abs(dict(servo.positions())["lift"] - 1.2) < 1e-12, servo
    servo.step(1.0, 50.0)
    assert dict(servo.positions()) == {"lift": 2.0, "spin": 10.0}
    servo.load(parse_robot(SERVO_ARM.replace('upper="2"', 'upper="0.5"')))
    assert dict(servo.positions())["lift"] == 0.5, "reloading clamps to new limits"
    servo.reset()
    servo.step(1.0, 50.0)
    assert servo.positions() == [("lift", -0.25), ("spin", 0.0)], servo
    later = Servo()
    later.set_targets([("lift", -0.5)])
    later.step(0.1, SERVO_GAIN)
    assert later.positions() == []
    later.load(parse_robot(SERVO_ARM))
    later.step(1.0, 50.0)
    assert dict(later.positions())["lift"] == -0.5, "setpoints survive until their joint loads"

    node = JointStatePublisher()
    single = '<robot><link name="base"/><link name="a"/><joint name="lift" type="revolute"><parent link="base"/><child link="a"/><limit lower="-1" upper="1"/></joint></robot>'
    assert node.tick(0.1, 0.0) is None
    node.load_description("<robot>")
    assert node.tick(0.1, 0.0) is None
    node.load_description(single)
    state = parse_joint_state(node.tick(0.1, 12.5))
    assert state.stamp == Stamp(12.0, 5e8) and state.positions == [("lift", 0.0)], state
    node.apply_trajectory(support.args('{"joint_names":["lift"],"points":[{"positions":[0.9]}]}'))
    assert parse_joint_state(node.tick(10.0, 0.0)).positions == [("lift", 0.9)]
    assert node.handle(RESET, {}).result is True
    assert parse_joint_state(node.tick(10.0, 0.0)).positions == [("lift", 0.0)]
    assert node.handle("/other", None) is None


def test_fsm_documents_transitions_and_node_services():
    document = FsmDocument.from_message(support.args(WAVE))
    assert FsmDocument.from_message(document.to_message()) == document
    for case in [WAVE.replace('"initial_state":"home"', '"initial_state":"nowhere"'), WAVE.replace('"name":"wave",', '"name":"home",'),
                 WAVE.replace('"next_state":"wave"}]', '"next_state":"gone"}]'), WAVE.replace('"on_arrival":"to_home"', '"on_arrival":"missing"'),
                 WAVE.replace('"name":"stay"', '"name":"to_home"'), WAVE.replace('"epsilon":0.02,"on_arrival":"to_wave"', '"epsilon":-1,"on_arrival":"to_wave"'),
                 WAVE.replace("[0.8,-0.5]", "[0.8]"), '{"initial_state":"a","states":[]}']:
        try:
            FsmDocument.from_message(support.args(case))
            raise AssertionError(case)
        except Rejected:
            pass
    fsm = Fsm(document, 1.0)
    assert fsm.current_target() == [("shoulder", 0.0), ("elbow", 0.0)]
    assert fsm.on_joint_states({"shoulder": 0.5, "elbow": 0.0}, 2.0) is None
    assert fsm.on_joint_states({"shoulder": 0.0}, 2.0) is None
    assert fsm.on_joint_states({"shoulder": 0.01, "elbow": -0.01}, 3.0) == [("shoulder", 0.8), ("elbow", -0.5)]
    assert (fsm.current_state().name, fsm.last_transition, fsm.time_in_state(3.5)) == ("wave", "to_wave", 0.5)
    other = Fsm(document, 0.0)
    for transition, works in [("to_home", False), ("to_wave", True), ("stay", True)]:
        try:
            other.fire(transition, 1.0)
            assert works, transition
        except Rejected:
            assert not works, transition

    directory = tempfile.mkdtemp(prefix="urdf_fsm_")
    try:
        node = FsmNode(os.path.join(directory, "saved"))

        def call(service, text):
            return node.handle(service, support.args(text), 0.0)

        assert wire.encode(node.status(0.0)) == '{"current_state":null,"time_in_state":0,"last_transition":null,"running":false}'
        deployed = call(UPDATE_LOGIC, NODE_FSM)
        assert wire.encode(deployed.values) == '{"current_state":"home"}'
        assert parse_joint_trajectory(deployed.publishes[0][1]) == [("j", 0.0)]
        assert not call(UPDATE_LOGIC, '{"initial_state":"x","states":[]}').result
        assert call(GET_LOGIC, "{}").values["initial_state"] == "home"
        assert parse_joint_trajectory(node.on_joint_states({"name": ["j"], "position": [0.05]}, 1.0)) == [("j", 1.0)]
        assert node.on_joint_states({"name": ["j"], "position": [1.0]}, 2.0) is None
        assert wire.encode(node.status(2.5)) == '{"current_state":"up","time_in_state":1.5,"last_transition":"go","running":true}'
        assert wire.encode(call(SET_RUNNING, '{"data":false}').values) == '{"running":false}'
        assert not call(FIRE_TRANSITION, '{"transition":"back"}').result
        assert not call(SET_RUNNING, '{"data":"yes"}').result
        resumed = call(SET_RUNNING, '{"data":true}')
        assert parse_joint_trajectory(resumed.publishes[0][1]) == [("j", 1.0)]
        fired = call(FIRE_TRANSITION, '{"transition":"back"}')
        assert fired.values == {"current_state": "home"} and parse_joint_trajectory(fired.publishes[0][1]) == [("j", 0.0)]

        assert call(LIST_SAVED, "{}").values == {"identifiers": []}
        assert call(SAVE_TO_FILE, '{"identifier":"zeta","initial_state":"draft","states":[]}').result
        assert call(SAVE_TO_FILE, NODE_FSM.replace("{", '{"identifier":"alpha-1",', 1)).result
        assert call(LIST_SAVED, "{}").values == {"identifiers": ["alpha-1", "zeta"]}
        assert wire.encode(call(LOAD_FROM_FILE, '{"identifier":"zeta"}').values) == '{"initial_state":"draft","states":[]}'
        for bad in ['{"identifier":"../x"}', '{"identifier":""}', '{"identifier":"missing"}', "{}"]:
            assert not call(LOAD_FROM_FILE, bad).result, bad
        assert not call(SAVE_TO_FILE, '{"identifier":"a/b","states":[]}').result
        assert node.handle("/other", {}, 0.0) is None
    finally:
        shutil.rmtree(directory, ignore_errors=True)
