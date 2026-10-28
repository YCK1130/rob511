import math

import support
from pendularm.ik import forward_kinematics, solve
from pendularm.lib.errors import Rejected


def assert_round_trip(lengths, x, y, phi=None):
    q = solve(lengths, x, y, phi)
    assert len(q) == len(lengths), q
    fx, fy = forward_kinematics(lengths, q)
    assert abs(fx - x) < 1e-9 and abs(fy - y) < 1e-9, (lengths, x, y, phi, q, fx, fy)
    if phi is not None and len(lengths) == 3:
        heading = sum(q)
        assert abs(math.sin(heading - phi)) < 1e-9 and math.cos(heading - phi) > 0.0, (heading, phi)


def rejected(lengths, x, y, phi=None):
    try:
        solve(lengths, x, y, phi)
    except Rejected as error:
        return bool(str(error))
    return False


def test_ik_solutions_round_trip_through_forward_kinematics():
    for lengths in ([1.3, 0.7], [1.0, 1.0], [1.1, 0.6, 0.4], [0.5, 0.9, 0.3]):
        for a in range(12):
            for b in range(12):
                for c in (0, 5):
                    q = [a * math.pi / 6.0, b * math.pi / 6.0 + 0.1, c * 0.7][:len(lengths)]
                    x, y = forward_kinematics(lengths, q)
                    phi = sum(q) if len(lengths) == 3 else None
                    assert_round_trip(lengths, x, y, phi)
                    assert_round_trip(lengths, x, y)
                    if len(lengths) == 2:
                        assert_round_trip(lengths, x, y, 123.0)


def test_ik_reach_limits_are_exact():
    l1, l2 = 1.5, 0.5
    for angle in (0.0, 0.3, 2.0, -2.5):
        c, s = math.cos(angle), math.sin(angle)
        assert_round_trip([l1, l2], (l1 + l2) * c, (l1 + l2) * s)
        assert_round_trip([l1, l2], (l1 - l2) * c, (l1 - l2) * s)
        assert rejected([l1, l2], 2.001 * c, 2.001 * s), "beyond full extension"
        assert rejected([l1, l2], 0.999 * c, 0.999 * s), "inside |l1 - l2|"
        lengths = [0.7, 0.5, 0.8]
        assert_round_trip(lengths, 2.0 * c, 2.0 * s, angle)
        assert_round_trip(lengths, 2.0 * c, 2.0 * s)
        assert rejected(lengths, 2.01 * c, 2.01 * s)
        assert rejected(lengths, 1.9 * c, 1.9 * s, angle + math.pi)
    assert_round_trip([1.0, 1.0], 0.0, 0.0)
    assert rejected([1.0, 1.0], math.nan, 0.0)
    assert rejected([1.0, 1.0, 1.0], 1.0, 0.0, math.inf)
