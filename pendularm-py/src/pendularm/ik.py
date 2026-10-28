import math

from pendularm import arm
from pendularm.arm import absolute_angles, clamp, rust_sum
from pendularm.lib.errors import Rejected

REACH_EPSILON = 1e-9
BEYOND_REACH = "target is beyond the arm's full extension"
INSIDE_REACH = "target is closer than the arm can fold to"


def solve(lengths, x, y, phi=None):
    if not math.isfinite(x) or not math.isfinite(y):
        raise Rejected("'x' and 'y' must be finite numbers")
    if len(lengths) == 2:
        return list(two_link(lengths[0], lengths[1], x, y))
    if len(lengths) == 3:
        if phi is None:
            phi = free_orientation(lengths, x, y)
        if not math.isfinite(phi):
            raise Rejected("'phi' must be a finite number")
        sine, cosine = arm.sincos(phi)
        wrist_x = x - lengths[2] * cosine
        wrist_y = y - lengths[2] * sine
        q1, q2 = two_link(lengths[0], lengths[1], wrist_x, wrist_y)
        return [q1, q2, phi - (q1 + q2)]
    raise Rejected("arm must have two or three links")


def free_orientation(lengths, x, y):
    l1, l2, l3 = lengths
    r = arm.hypot(x, y)
    if r > l1 + l2 + l3 + REACH_EPSILON:
        raise Rejected(BEYOND_REACH)
    low = max(abs(l1 - l2), abs(r - l3))
    high = min(l1 + l2, r + l3)
    if low > high + REACH_EPSILON:
        raise Rejected(INSIDE_REACH)
    theta = math.atan2(y, x)
    if r < REACH_EPSILON:
        return theta
    wrist_distance = 0.5 * (low + high)
    cos_offset = clamp((r * r + l3 * l3 - wrist_distance * wrist_distance) / (2.0 * r * l3), -1.0, 1.0)
    return theta + math.acos(cos_offset)


def two_link(l1, l2, x, y):
    distance_squared = x * x + y * y
    distance = math.sqrt(distance_squared)
    if distance > l1 + l2 + REACH_EPSILON:
        raise Rejected(BEYOND_REACH)
    if distance < abs(l1 - l2) - REACH_EPSILON:
        raise Rejected(INSIDE_REACH)
    cos_q2 = clamp((distance_squared - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -1.0, 1.0)
    q2 = math.acos(cos_q2)
    sine, cosine = arm.sincos(q2)
    q1 = math.atan2(y, x) - math.atan2(l2 * sine, l1 + l2 * cosine)
    return q1, q2


def forward_kinematics(lengths, q):
    phi = absolute_angles(q)
    x = rust_sum(length * arm.cos(angle) for length, angle in zip(lengths, phi))
    y = rust_sum(length * arm.sin(angle) for length, angle in zip(lengths, phi))
    return x, y
