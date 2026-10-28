import math

from urdf_fk.lib.errors import Rejected
from urdf_fk.lib.services import ok
from urdf_fk.msgs import JointState, Stamp, joint_state_message, parse_joint_trajectory
from urdf_fk.nodes.robot_state_publisher_node.services import parse_description
from urdf_fk.servo import SERVO_GAIN, Servo

JOINT_STATES = "/joint_states"
JOINT_TRAJECTORY = "/joint_trajectory"
RESET = "/joint_state_publisher/reset"


def wall_stamp(now):
    whole = math.trunc(now)
    return Stamp(float(whole), float(round((now - whole) * 1e9)))


class JointStatePublisher:
    def __init__(self):
        self.servo = Servo()
        self.loaded = False

    def __repr__(self):
        return "JointStatePublisher(loaded={}, servo={!r})".format(self.loaded, self.servo)

    def load_description(self, value):
        try:
            robot = parse_description(value)
        except Rejected:
            return
        self.servo.load(robot)
        self.loaded = True

    def apply_trajectory(self, message):
        targets = parse_joint_trajectory(message)
        if targets is not None:
            self.servo.set_targets(targets)

    def handle(self, service, args):
        if service != RESET:
            return None
        self.servo.reset()
        return ok({})

    def tick(self, dt, now):
        if not self.loaded:
            return None
        self.servo.step(dt, SERVO_GAIN)
        return joint_state_message(JointState(wall_stamp(now), self.servo.positions()))
