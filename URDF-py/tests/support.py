import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SOURCE = ROOT / "src"
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))

from urdf_fk.lib.errors import Rejected
from urdf_fk.urdf import parse_robot

TWO_LINK_ARM = """<?xml version="1.0"?>
<robot name="two_link_arm" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <link name="base_link"/>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/><child link="upper_arm"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1"/>
  </joint>
  <link name="upper_arm"><visual><geometry><cylinder radius="0.05" length="0.5"/></geometry></visual></link>
  <joint name="elbow_mount" type="fixed">
    <parent link="upper_arm"/><child link="forearm"/>
    <origin xyz="0.5 0 0" rpy="0 1.5707963267948966 0"/>
  </joint>
  <link name="forearm"/>
</robot>"""

MIXED = """<robot>
  <link name="tool"/><link name="base"/><link name="slide"/><link name="arm"/><link name="wheel"/>
  <joint name="lift" type="prismatic"><parent link="base"/><child link="slide"/><origin xyz="0 0 0.3" rpy="0 0 1.5707963267948966"/><axis xyz="2 0 0"/><limit lower="0" upper="1"/></joint>
  <joint name="swing" type="revolute"><parent link="slide"/><child link="arm"/><origin xyz="0.2 0 0" rpy="0.3 -0.2 0.1"/><axis xyz="1 1 0"/><limit lower="-2" upper="2"/></joint>
  <joint name="tool_mount" type="fixed"><parent link="arm"/><child link="tool"/><origin xyz="0.4 0 0"/></joint>
  <joint name="spin" type="continuous"><parent link="base"/><child link="wheel"/><origin xyz="0 -0.3 0"/><axis xyz="0 0 3"/></joint>
</robot>"""

SPIN_ARM = """<robot><link name="base"/><link name="tip"/>
  <joint name="spin" type="continuous"><parent link="base"/><child link="tip"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint></robot>"""


def args(text):
    return json.loads(text)


def fetch_urdf():
    return (ROOT / "robots" / "fetch" / "fetch.urdf").read_text(encoding="utf-8")


def rejected(text):
    try:
        parse_robot(text)
    except Rejected as error:
        assert str(error), "empty error for {!r}".format(text)
        return True
    return False


def close_lists(actual, expected, tolerance=1e-6):
    return len(actual) == len(expected) and all(abs(a - b) < tolerance for a, b in zip(actual, expected))


def close_vectors(actual, expected, tolerance=1e-9):
    return (actual - expected).norm() < tolerance


def set_description(ros, value):
    reply = ros.call_service("/param_server/set_param", {"name": "robot_description", "value": value})
    assert reply["result"] is True, reply
    return reply["values"]["version"]


def wait_for_status(ros, version, timeout=3.0):
    deadline = time.monotonic() + timeout
    while True:
        reply = ros.call_service("/param_server/get_param", {"name": "/robot_state_publisher/description_status"})
        status = reply["values"]["value"]
        if isinstance(status, dict) and status.get("version", 0) >= version:
            return status
        assert time.monotonic() < deadline, "no description status for version {}".format(version)
        time.sleep(0.02)


def load_robot(ros, urdf):
    return wait_for_status(ros, set_description(ros, urdf))


def take(ros, topic):
    taken = [message for message in ros.pending if message.get("op") == "publish" and message.get("topic") == topic]
    ros.pending[:] = [message for message in ros.pending if message not in taken]
    return [message["msg"] for message in taken]


def listen(ros, seconds):
    try:
        ros.wait_for(lambda message: False, seconds)
    except TimeoutError:
        pass


def stamp_sec(message):
    transforms = message.get("transforms") or []
    return transforms[0]["header"]["stamp"]["sec"] if transforms else None


def next_with_stamp(ros, topic, sec, timeout=3.0):
    return ros.next_message(topic, timeout=timeout, match=lambda msg: stamp_sec(msg) == sec)


def fresh(ros, topic, settle=0.25):
    listen(ros, settle)
    take(ros, topic)
    return ros.next_message(topic)


def publish_joint_states(ros, sec, joints):
    ros.advertise("/joint_states", "sensor_msgs/JointState")
    ros.publish("/joint_states", {
        "header": {"stamp": {"sec": sec, "nanosec": 42}, "frame_id": ""},
        "name": [name for name, _ in joints],
        "position": [q for _, q in joints],
    })


def world_matrices(message):
    return {entry["child_frame_id"]: entry["matrix"] for entry in message["transforms"]}
