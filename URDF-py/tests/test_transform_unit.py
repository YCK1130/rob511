import math

import support
from urdf_fk.transform import IDENTITY, UNIT_X, ZERO, Quat, Transform, Vec3

TOLERANCE = 1e-12


def rx(a):
    s, c = math.sin(a), math.cos(a)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def ry(a):
    s, c = math.sin(a), math.cos(a)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def rz(a):
    s, c = math.sin(a), math.cos(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def matmul(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def assert_matrix_close(actual, expected, tolerance=TOLERANCE):
    for r in range(3):
        for c in range(3):
            assert abs(actual[r][c] - expected[r][c]) < tolerance, (actual, expected)


def assert_rotation(m):
    transpose = [[m[c][r] for c in range(3)] for r in range(3)]
    assert_matrix_close(matmul(m, transpose), [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
           + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    assert abs(det - 1.0) < TOLERANCE, det


def test_rpy_axis_angle_and_rotate_agree_with_matrices():
    for angle in (0.3, -1.2, math.pi / 2, 2.9):
        assert_matrix_close(Quat.from_rpy(angle, 0.0, 0.0).to_matrix(), rx(angle))
        assert_matrix_close(Quat.from_rpy(0.0, angle, 0.0).to_matrix(), ry(angle))
        assert_matrix_close(Quat.from_rpy(0.0, 0.0, angle).to_matrix(), rz(angle))
    assert_matrix_close(Quat.from_rpy(0.4, -0.7, 1.9).to_matrix(), matmul(rz(1.9), matmul(ry(-0.7), rx(0.4))))
    q = Quat.from_rpy(0.4, -0.7, 1.9)
    v = Vec3(0.3, -2.0, 1.5)
    m = q.to_matrix()
    expected = Vec3(*[m[r][0] * v.x + m[r][1] * v.y + m[r][2] * v.z for r in range(3)])
    assert support.close_vectors(q.rotate(v), expected, TOLERANCE)
    axis = Vec3(1.0, 1.0, 0.0).normalized()
    half_turn = Quat.from_axis_angle(axis, math.pi)
    assert support.close_vectors(half_turn.rotate(UNIT_X), Vec3(0.0, 1.0, 0.0), TOLERANCE)
    assert support.close_vectors(half_turn.rotate(axis), axis, TOLERANCE)
    assert_matrix_close(Quat.from_axis_angle(Vec3(0.0, 0.0, 1.0), 0.8).to_matrix(), rz(0.8))
    for rpy in [(math.pi, 0.0, 0.0), (0.0, math.pi, 0.0), (0.0, 0.0, math.pi - 1e-9), (math.pi, math.pi, math.pi), (-math.pi, 1e-9, math.pi)]:
        rotation = Quat.from_rpy(*rpy)
        assert abs(rotation.norm() - 1.0) < TOLERANCE
        assert_rotation(rotation.to_matrix())
    assert ZERO.normalized() is None and Vec3(math.nan, 0.0, 0.0).normalized() is None
    assert support.close_vectors(Vec3(0.0, 0.0, 2.0).normalized(), Vec3(0.0, 0.0, 1.0))


def test_compose_order_identity_column_major_and_long_chains():
    parent = Transform(Vec3(1.0, 0.0, 0.0), Quat.from_rpy(0.0, 0.0, math.pi / 2))
    child = Transform(Vec3(2.0, 0.0, 0.0))
    composed = parent.compose(child)
    assert support.close_vectors(composed.translation, Vec3(1.0, 2.0, 0.0), TOLERANCE)
    point = Vec3(0.2, -0.4, 0.9)
    assert support.close_vectors(composed.apply(point), parent.apply(child.apply(point)), TOLERANCE)
    a = Transform.from_xyz_rpy(Vec3(0.1, 0.2, 0.3), Vec3(0.5, -0.2, 1.1))
    b = Transform.from_xyz_rpy(Vec3(-1.0, 0.4, 2.0), Vec3(-0.3, 0.9, 0.2))
    c = Transform.from_xyz_rpy(Vec3(0.0, -0.7, 0.5), Vec3(2.0, 0.1, -1.4))
    left, right = a.compose(b).compose(c), a.compose(b.compose(c))
    assert support.close_vectors(left.translation, right.translation, TOLERANCE)
    assert_matrix_close(left.rotation.to_matrix(), right.rotation.to_matrix())
    for neutral in (IDENTITY.compose(a), a.compose(IDENTITY)):
        assert support.close_vectors(neutral.translation, a.translation, TOLERANCE)
        assert_matrix_close(neutral.rotation.to_matrix(), a.rotation.to_matrix())
    t = Transform.from_xyz_rpy(Vec3(1.0, 2.0, 3.0), Vec3(0.0, 0.0, math.pi / 2))
    m = t.to_column_major()
    assert m[12:15] == [1.0, 2.0, 3.0] and [m[3], m[7], m[11], m[15]] == [0.0, 0.0, 0.0, 1.0], m
    r = t.rotation.to_matrix()
    assert all(m[4 * col + row] == r[row][col] for row in range(3) for col in range(3))
    assert abs(m[1] - 1.0) < TOLERANCE and abs(m[4] + 1.0) < TOLERANCE, m
    step = Transform.from_xyz_rpy(Vec3(0.1, 0.0, 0.05), Vec3(0.31, -0.17, 0.53))
    pose = IDENTITY
    for _ in range(10000):
        pose = pose.compose(step)
    assert abs(pose.rotation.norm() - 1.0) < 1e-12
    assert_rotation(pose.rotation.to_matrix())
