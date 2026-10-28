from dataclasses import dataclass
from typing import Optional

from urdf_fk.urdf import Limit

SERVO_GAIN = 6.0


def clamp(value, low, high):
    return max(low, min(high, value))


@dataclass
class ServoJoint:
    name: str
    limit: Optional[Limit]
    position: float = 0.0

    def clamp(self, q):
        if self.limit is None:
            return q
        return clamp(q, self.limit.lower, self.limit.upper)

    def rest(self):
        if self.limit is None:
            return 0.0
        return (self.limit.lower + self.limit.upper) / 2.0


def limit_of(joint):
    return None if joint.kind == "continuous" else joint.limit


class Servo:
    def __init__(self):
        self.joints = []
        self.setpoints = {}

    def __repr__(self):
        return "Servo(joints={!r}, setpoints={!r})".format(self.joints, self.setpoints)

    def load(self, robot):
        previous = dict(self.positions())
        joints = []
        for joint in robot.movable_joints():
            servo_joint = ServoJoint(joint.name, limit_of(joint))
            servo_joint.position = servo_joint.clamp(previous.get(joint.name, 0.0))
            joints.append(servo_joint)
        self.joints = joints

    def set_targets(self, targets):
        for name, q in targets:
            self.setpoints[name] = q

    def reset(self):
        self.set_targets([(joint.name, joint.rest()) for joint in self.joints])

    def step(self, dt, gain):
        fraction = clamp(gain * dt, 0.0, 1.0)
        for joint in self.joints:
            if joint.name in self.setpoints:
                target = joint.clamp(self.setpoints[joint.name])
                joint.position = joint.clamp(joint.position + (target - joint.position) * fraction)

    def positions(self):
        return [(joint.name, joint.position) for joint in self.joints]
