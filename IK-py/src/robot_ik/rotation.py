import math

from robot_ik.transform import ZERO, Quat, Vec3

NEAR_HALF_TURN_COSINE = -0.999999


def quaternion_matrix(x, y, z, w):
    return Quat(w, x, y, z).normalized().to_matrix()


def multiply(a, b):
    return [[a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c] for c in range(3)] for r in range(3)]


def transpose(m):
    return [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]]


def skew_part(m):
    return Vec3(m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1])


def half_trace_cosine(m):
    return (m[0][0] + m[1][1] + m[2][2] - 1.0) / 2.0


def angle(m):
    return math.atan2(skew_part(m).norm() / 2.0, half_trace_cosine(m))


def rotation_vector(m):
    theta = angle(m)
    v = skew_part(m)
    v_norm = v.norm()
    cosine = half_trace_cosine(m)
    if cosine > NEAR_HALF_TURN_COSINE:
        return ZERO if v_norm == 0.0 else v * (theta / v_norm)
    return half_turn_axis(m, max(cosine, -1.0), v) * theta


def half_turn_axis(m, cosine, v):
    scale = 1.0 - cosine

    def outer(r, c):
        return ((m[r][c] + m[c][r]) / 2.0 - (cosine if r == c else 0.0)) / scale

    pivot = 0
    for k in range(3):
        if outer(k, k) > outer(pivot, pivot):
            pivot = k
    axis = Vec3(outer(0, pivot), outer(1, pivot), outer(2, pivot)).normalized() or Vec3(1.0, 0.0, 0.0)
    return axis * -1.0 if axis.dot(v) < 0.0 else axis
