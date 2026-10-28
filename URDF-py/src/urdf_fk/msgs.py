import math
from dataclasses import dataclass, field
from typing import List, Tuple

from urdf_fk.kinematics import Edge
from urdf_fk.lib import wire
from urdf_fk.transform import Quat, Transform, Vec3

GLOBAL_FRAME = "global_frame"


@dataclass(frozen=True)
class Stamp:
    sec: float = 0.0
    nanosec: float = 0.0

    @classmethod
    def from_message(cls, stamp):
        sec = wire.number(wire.field(stamp, "sec"))
        nanosec = wire.number(wire.field(stamp, "nanosec"))
        if sec is None or nanosec is None:
            return None
        return cls(sec, nanosec)

    @classmethod
    def of_message(cls, message):
        return cls.from_message(wire.field(wire.field(message, "header"), "stamp"))

    def to_message(self):
        return {"sec": self.sec, "nanosec": self.nanosec}


ZERO_STAMP = Stamp()


@dataclass
class JointState:
    stamp: Stamp
    positions: List[Tuple[str, float]] = field(default_factory=list)


def header(stamp, frame_id):
    return {"stamp": stamp.to_message(), "frame_id": frame_id}


def vector_message(v):
    return {"x": v.x, "y": v.y, "z": v.z}


def quat_message(q):
    return {"x": q.x, "y": q.y, "z": q.z, "w": q.w}


def parse_vector(value):
    numbers = [wire.number(wire.field(value, axis)) for axis in ("x", "y", "z")]
    return None if None in numbers else Vec3(*numbers)


def parse_quat(value):
    numbers = [wire.number(wire.field(value, axis)) for axis in ("w", "x", "y", "z")]
    return None if None in numbers else Quat(*numbers).normalized()


def tf_message(stamp, edges):
    return {"transforms": [
        {
            "header": header(stamp, edge.parent),
            "child_frame_id": edge.child,
            "transform": {
                "translation": vector_message(edge.transform.translation),
                "rotation": quat_message(edge.transform.rotation),
            },
        }
        for edge in edges
    ]}


def parse_tf_entry(entry):
    transform = wire.field(entry, "transform")
    parent = wire.text(wire.field(wire.field(entry, "header"), "frame_id"))
    child = wire.text(wire.field(entry, "child_frame_id"))
    translation = parse_vector(wire.field(transform, "translation"))
    rotation = parse_quat(wire.field(transform, "rotation"))
    if None in (parent, child, translation, rotation):
        return None
    return Edge(parent, child, Transform(translation, rotation))


def parse_tf(message):
    entries = wire.array(wire.field(message, "transforms"))
    if entries is None:
        return None
    edges = [parse_tf_entry(entry) for entry in entries]
    if None in edges:
        return None
    stamp = Stamp.of_message(entries[0]) if entries else None
    return (stamp or ZERO_STAMP), edges


def xform_world_message(stamp, poses):
    return {"transforms": [
        {"header": header(stamp, GLOBAL_FRAME), "child_frame_id": link, "matrix": pose.to_column_major()}
        for link, pose in poses
    ]}


def pose_message(pose):
    return {"position": vector_message(pose.translation), "orientation": quat_message(pose.rotation)}


def parse_pose(message):
    position = parse_vector(wire.field(message, "position"))
    orientation = parse_quat(wire.field(message, "orientation"))
    if position is None or orientation is None:
        return None
    return Transform(position, orientation)


def joint_state_message(state):
    return {
        "header": header(state.stamp, ""),
        "name": [name for name, _ in state.positions],
        "position": [q for _, q in state.positions],
        "velocity": [],
        "effort": [],
    }


def named_finite_pairs(names, values):
    pairs = []
    for name, value in zip(names, values):
        number = wire.number(value)
        if isinstance(name, str) and number is not None and math.isfinite(number):
            pairs.append((name, number))
    return pairs


def parse_joint_state(message):
    names = wire.array(wire.field(message, "name"))
    positions = wire.array(wire.field(message, "position"))
    if names is None or positions is None:
        return None
    return JointState(Stamp.of_message(message) or ZERO_STAMP, named_finite_pairs(names, positions))


def joint_trajectory_message(targets):
    point = {
        "positions": [q for _, q in targets],
        "velocities": [],
        "accelerations": [],
        "time_from_start": ZERO_STAMP.to_message(),
    }
    return {"joint_names": [name for name, _ in targets], "points": [point]}


def parse_joint_trajectory(message):
    names = wire.array(wire.field(message, "joint_names"))
    points = wire.array(wire.field(message, "points"))
    if names is None or not points:
        return None
    positions = wire.array(wire.field(points[-1], "positions"))
    if positions is None:
        return None
    return named_finite_pairs(names, positions)
