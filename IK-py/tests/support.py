import math
import time
import xml.etree.ElementTree as ElementTree
from pathlib import Path

from rosbridge_client import Rosbridge

TESTS = Path(__file__).resolve().parent
SET_PARAM = "/param_server/set_param"
GET_PARAM = "/param_server/get_param"
JACOBIAN = "/ik/robot_jacobian"
STEP = "/ik/solve_robot_step"
SOLVE = "/ik/solve_robot"
PICKUP_TIMEOUT = 3.0

TWO_LINK = """<robot name="two_link">
  <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/>
    <origin xyz="1 0 0"/></joint>
</robot>"""

TWIN_ARMS = """<?xml version="1.0"?>
<robot name="twin" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <link name="torso"/>
  <link name="base"/>
  <joint name="lift" type="prismatic"><parent link="base"/><child link="torso"/>
    <origin xyz="0.1 0 0.4" rpy="0 0 1.5707963267948966"/><axis xyz="2 0 0"/><limit lower="-0.5" upper="0.5"/></joint>
  <link name="left_upper"/><link name="left_fore"/><link name="left_wrist"/><link name="left_hand"/>
  <joint name="left_shoulder" type="revolute"><parent link="torso"/><child link="left_upper"/>
    <origin xyz="0 0.3 0.2" rpy="0.4 -0.2 0.3"/><axis xyz="0 1 1"/><limit lower="-2" upper="2"/></joint>
  <joint name="left_offset" type="fixed"><parent link="left_upper"/><child link="left_fore"/>
    <origin xyz="0.35 0 0" rpy="0 0.5 0"/></joint>
  <joint name="left_elbow" type="continuous"><parent link="left_fore"/><child link="left_wrist"/>
    <origin xyz="0.3 0.05 0" rpy="-0.3 0 0.2"/><axis xyz="3 0 -1"/></joint>
  <joint name="left_tool" type="fixed"><parent link="left_wrist"/><child link="left_hand"/>
    <origin xyz="0.12 0 0.02" rpy="0 0 0.7"/></joint>
  <link name="right_upper"/><link name="right_hand"/>
  <joint name="right_shoulder" type="revolute"><parent link="torso"/><child link="right_upper"/>
    <origin xyz="0 -0.3 0.2"/><axis xyz="0 1 0"/><limit lower="-2" upper="2"/></joint>
  <joint name="right_tool" type="fixed"><parent link="right_upper"/><child link="right_hand"/>
    <origin xyz="0.4 0 0"/></joint>
  <gazebo reference="left_shoulder"><joint name="left_shoulder"/></gazebo>
</robot>"""


def serial_arm(axes, name="serial", lower=-3.0, upper=3.0, offset="0 0.04 0.25", rpy="0.15 -0.1 0.05"):
    parts = ['<robot name="{}"><link name="link0"/>'.format(name)]
    for index, axis in enumerate(axes):
        parts.append(
            '<link name="link{child}"/><joint name="joint{index}" type="revolute"><parent link="link{index}"/>'
            '<child link="link{child}"/><origin xyz="{offset}" rpy="{rpy}"/><axis xyz="{axis}"/>'
            '<limit lower="{lower}" upper="{upper}"/></joint>'.format(
                index=index, child=index + 1, offset=offset, rpy=rpy, axis=axis, lower=lower, upper=upper))
    parts.append('<link name="tool"/><joint name="tool_mount" type="fixed"><parent link="link{}"/>'
                 '<child link="tool"/><origin xyz="0 0 0.1"/></joint></robot>'.format(len(axes)))
    return "".join(parts)


SEVEN_DOF = serial_arm(["0 0 1", "0 1 0", "1 0 0", "0 1 0", "0 0 1", "0 1 0", "1 0 0"], "seven")
EIGHT_DOF = serial_arm(["0 0 1", "0 1 0", "0 0 1", "0 1 0", "1 0 0", "0 1 0", "0 0 1", "1 1 0"], "eight")


def fetch_urdf():
    return (TESTS / "robots" / "fetch.urdf").read_text(encoding="utf-8")


def bulky_robot(target_bytes):
    parts = ['<robot name="bulky"><link name="base"/><link name="tip"/>'
             '<joint name="hinge" type="revolute"><parent link="base"/><child link="tip"/>'
             '<origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1"/></joint>']
    size = len(parts[0])
    index = 0
    while size < target_bytes:
        piece = ('<link name="sensor_{0:06d}"><visual><geometry><box size="0.01 0.01 0.01"/></geometry></visual></link>'
                 '<joint name="sensor_mount_{0:06d}" type="fixed"><parent link="base"/><child link="sensor_{0:06d}"/>'
                 '<origin xyz="0 0 {1}"/></joint>').format(index, index * 1e-3)
        parts.append(piece)
        size += len(piece)
        index += 1
    parts.append("</robot>")
    return "".join(parts)


def connect():
    return Rosbridge(timeout=10.0)


def set_description(ros, value):
    reply = ros.call_service(SET_PARAM, {"name": "robot_description", "value": value})
    assert reply["result"] is True, reply
    return reply["values"]["version"]


def call_for_version(ros, service, args, version):
    deadline = time.monotonic() + PICKUP_TIMEOUT
    while True:
        reply = ros.call_service(service, args, timeout=30.0)
        if reply["values"].get("description_version", 0) >= version:
            return reply
        assert time.monotonic() < deadline, "no reply for description version {}: {}".format(version, reply)
        time.sleep(0.05)


def load(ros, urdf, endeffector):
    version = set_description(ros, urdf)
    call_for_version(ros, JACOBIAN, {"joint_state": joint_state({}), "endeffector_frame": endeffector}, version)
    return version


def joint_state(positions):
    return {"name": list(positions), "position": list(positions.values())}


def pose(position, quaternion=(0.0, 0.0, 0.0, 1.0)):
    x, y, z = position
    qx, qy, qz, qw = quaternion
    return {"position": {"x": x, "y": y, "z": z}, "orientation": {"x": qx, "y": qy, "z": qz, "w": qw}}


def step_args(positions, endeffector, target, method, step_length, damping, position_only=True):
    return {
        "joint_state": joint_state(positions),
        "endeffector_frame": endeffector,
        "endeffector_pose": target,
        "ik_position_only": position_only,
        "method": method,
        "step_length": step_length,
        "damping": damping,
    }


def solve_args(positions, endeffector, target, method, step_length, damping, position_only=True,
               position_tolerance=1e-4, orientation_tolerance=1e-3, max_iterations=2000):
    args = step_args(positions, endeffector, target, method, step_length, damping, position_only)
    args.update(position_tolerance=position_tolerance, orientation_tolerance=orientation_tolerance,
                max_iterations=max_iterations)
    return args


def solution_positions(reply):
    solution = reply["values"]["configuration_solution"]
    return dict(zip(solution["name"], solution["position"]))


def close(actual, expected, tolerance=1e-6):
    return len(actual) == len(expected) and all(abs(a - b) <= tolerance for a, b in zip(actual, expected))


def matmul(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(len(b))) for c in range(len(b[0]))] for r in range(len(a))]


def transpose(m):
    return [list(row) for row in zip(*m)]


def rotation_about(axis, angle):
    norm = math.sqrt(sum(value * value for value in axis))
    x, y, z = (value / norm for value in axis)
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]


def rpy_matrix(roll, pitch, yaw):
    return matmul(rotation_about((0, 0, 1), yaw), matmul(rotation_about((0, 1, 0), pitch), rotation_about((1, 0, 0), roll)))


def homogeneous(rotation, translation):
    return [rotation[0] + [translation[0]], rotation[1] + [translation[1]], rotation[2] + [translation[2]], [0.0, 0.0, 0.0, 1.0]]


def quaternion_matrix(x, y, z, w):
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def matrix_quaternion(m):
    w = math.sqrt(max(0.0, 1 + m[0][0] + m[1][1] + m[2][2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + m[0][0] - m[1][1] - m[2][2])) / 2, m[2][1] - m[1][2])
    y = math.copysign(math.sqrt(max(0.0, 1 - m[0][0] + m[1][1] - m[2][2])) / 2, m[0][2] - m[2][0])
    z = math.copysign(math.sqrt(max(0.0, 1 - m[0][0] - m[1][1] + m[2][2])) / 2, m[1][0] - m[0][1])
    return x, y, z, w


def rotation_angle(m):
    v = (m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1])
    return math.atan2(math.sqrt(sum(value * value for value in v)) / 2, (m[0][0] + m[1][1] + m[2][2] - 1) / 2)


def local(tag):
    return tag.rsplit("}", 1)[-1]


def numbers(text, default):
    return [float(token) for token in text.split()] if text is not None else default


class ReferenceRobot:
    def __init__(self, urdf):
        root = ElementTree.fromstring(urdf)
        self.joints = {}
        for element in root:
            if local(element.tag) != "joint":
                continue
            child = {local(node.tag): node for node in element}
            origin = child.get("origin")
            xyz = numbers(origin.get("xyz") if origin is not None else None, [0.0, 0.0, 0.0])
            rpy = numbers(origin.get("rpy") if origin is not None else None, [0.0, 0.0, 0.0])
            axis_node = child.get("axis")
            axis = numbers(axis_node.get("xyz") if axis_node is not None else None, [1.0, 0.0, 0.0])
            limit = child.get("limit")
            bounds = None
            if element.get("type") in ("revolute", "prismatic"):
                bounds = (float(limit.get("lower", 0)), float(limit.get("upper", 0)))
            self.joints[child["child"].get("link")] = {
                "name": element.get("name"), "type": element.get("type"), "parent": child["parent"].get("link"),
                "origin": homogeneous(rpy_matrix(*rpy), xyz), "axis": axis, "limits": bounds,
            }

    def chain(self, link):
        joints = []
        while link in self.joints:
            joints.append(self.joints[link])
            link = self.joints[link]["parent"]
        return joints[::-1]

    def movable(self, link):
        return [joint["name"] for joint in self.chain(link) if joint["type"] != "fixed"]

    def limits(self, link):
        return {joint["name"]: joint["limits"] for joint in self.chain(link) if joint["limits"] is not None}

    def fk(self, link, positions):
        pose = homogeneous([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0, 0.0, 0.0])
        for joint in self.chain(link):
            q = positions.get(joint["name"], 0.0)
            pose = matmul(pose, joint["origin"])
            if joint["type"] in ("revolute", "continuous"):
                pose = matmul(pose, homogeneous(rotation_about(joint["axis"], q), [0.0, 0.0, 0.0]))
            elif joint["type"] == "prismatic":
                pose = matmul(pose, homogeneous([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [q * a for a in joint["axis"]]))
        return pose

    def point(self, link, positions):
        pose = self.fk(link, positions)
        return [pose[0][3], pose[1][3], pose[2][3]]

    def rotation(self, link, positions):
        return [row[:3] for row in self.fk(link, positions)[:3]]

    def numeric_jacobian(self, link, positions, h=1e-6):
        rows = []
        for name in self.movable(link):
            ahead, behind = dict(positions), dict(positions)
            ahead[name] = positions.get(name, 0.0) + h
            behind[name] = positions.get(name, 0.0) - h
            linear = [(a - b) / (2 * h) for a, b in zip(self.point(link, ahead), self.point(link, behind))]
            delta = matmul(self.rotation(link, ahead), transpose(self.rotation(link, behind)))
            angular = [(delta[2][1] - delta[1][2]) / (4 * h), (delta[0][2] - delta[2][0]) / (4 * h), (delta[1][0] - delta[0][1]) / (4 * h)]
            rows.append(linear + angular)
        return rows

    def position_error(self, link, positions, target):
        return math.dist(self.point(link, positions), target)

    def orientation_error(self, link, positions, quaternion):
        return rotation_angle(matmul(transpose(quaternion_matrix(*quaternion)), self.rotation(link, positions)))


def solve_linear(matrix, rhs):
    n = len(rhs)
    rows = [list(matrix[r]) + [rhs[r]] for r in range(n)]
    for column in range(n):
        pivot = max(range(column, n), key=lambda r: abs(rows[r][column]))
        rows[column], rows[pivot] = rows[pivot], rows[column]
        for r in range(n):
            if r != column:
                factor = rows[r][column] / rows[column][column]
                rows[r] = [a - factor * b for a, b in zip(rows[r], rows[column])]
    return [rows[r][n] / rows[r][r] for r in range(n)]


def pseudoinverse_delta(columns, error, damping):
    width = len(error)
    system = [[sum(column[r] * column[c] for column in columns) + (damping * damping if r == c else 0.0)
               for c in range(width)] for r in range(width)]
    weights = solve_linear(system, error)
    return [sum(column[k] * weights[k] for k in range(width)) for column in columns]
