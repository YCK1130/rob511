from dataclasses import dataclass

from urdf_fk.kinematics import joint_edges
from urdf_fk.lib import wire
from urdf_fk.lib.errors import Rejected
from urdf_fk.msgs import ZERO_STAMP, parse_joint_state, tf_message
from urdf_fk.urdf import parse_robot

DESCRIPTION_STATUS = "/robot_state_publisher/description_status"


@dataclass
class DescriptionStatus:
    version: int
    accepted: bool
    error: str
    loaded_version: int
    root_link: str

    def to_message(self):
        return {
            "version": self.version,
            "accepted": self.accepted,
            "error": self.error,
            "loaded_version": self.loaded_version,
            "root_link": self.root_link,
        }


class RobotState:
    def __init__(self):
        self.robot = None
        self.loaded_version = 0
        self.positions = {}
        self.stamp = ZERO_STAMP

    def __repr__(self):
        root = None if self.robot is None else self.robot.root_name()
        return "RobotState(root={!r}, loaded_version={}, stamp={}, positions={})".format(
            root, self.loaded_version, self.stamp, self.positions)

    def load(self, version, robot):
        self.robot = robot
        self.loaded_version = version

    def status(self, version, error=None):
        if self.robot is None:
            loaded_version, root_link = 0, ""
        else:
            loaded_version, root_link = self.loaded_version, self.robot.root_name()
        return DescriptionStatus(version, error is None, error or "", loaded_version, root_link)

    def apply_joint_states(self, message):
        state = parse_joint_state(message)
        if state is not None:
            self.positions = dict(state.positions)
            self.stamp = state.stamp

    def tf_message(self):
        if self.robot is None:
            return None
        return tf_message(self.stamp, joint_edges(self.robot, self.positions))


def parse_description(value):
    text = wire.text(value)
    if text is None:
        raise Rejected("robot_description is not a JSON string")
    return parse_robot(text)
