import math


class Vec3:
    __slots__ = ("x", "y", "z")

    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z

    def __repr__(self):
        return "Vec3({}, {}, {})".format(self.x, self.y, self.z)

    def __eq__(self, other):
        return isinstance(other, Vec3) and (self.x, self.y, self.z) == (other.x, other.y, other.z)

    def __add__(self, other):
        return Vec3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other):
        return Vec3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, factor):
        return Vec3(self.x * factor, self.y * factor, self.z * factor)

    def dot(self, other):
        return self.x * other.x + self.y * other.y + self.z * other.z

    def cross(self, other):
        return Vec3(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )

    def norm(self):
        return math.sqrt(self.dot(self))

    def normalized(self):
        norm = self.norm()
        if norm > 0.0 and math.isfinite(norm):
            return self * (1.0 / norm)
        return None

    def to_list(self):
        return [self.x, self.y, self.z]


ZERO = Vec3(0.0, 0.0, 0.0)
UNIT_X = Vec3(1.0, 0.0, 0.0)
UNIT_Y = Vec3(0.0, 1.0, 0.0)
UNIT_Z = Vec3(0.0, 0.0, 1.0)


class Quat:
    __slots__ = ("w", "x", "y", "z")

    def __init__(self, w, x, y, z):
        self.w = w
        self.x = x
        self.y = y
        self.z = z

    def __repr__(self):
        return "Quat(w={}, x={}, y={}, z={})".format(self.w, self.x, self.y, self.z)

    def __eq__(self, other):
        return isinstance(other, Quat) and (self.w, self.x, self.y, self.z) == (other.w, other.x, other.y, other.z)

    @classmethod
    def from_axis_angle(cls, unit_axis, angle):
        sin_half = math.sin(angle / 2.0)
        cos_half = math.cos(angle / 2.0)
        return cls(cos_half, unit_axis.x * sin_half, unit_axis.y * sin_half, unit_axis.z * sin_half)

    @classmethod
    def from_rpy(cls, roll, pitch, yaw):
        about_x = cls.from_axis_angle(UNIT_X, roll)
        about_y = cls.from_axis_angle(UNIT_Y, pitch)
        about_z = cls.from_axis_angle(UNIT_Z, yaw)
        return about_z * about_y * about_x

    def vector_part(self):
        return Vec3(self.x, self.y, self.z)

    def norm(self):
        return math.sqrt(self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z)

    def normalized(self):
        norm = self.norm()
        if norm > 0.0 and math.isfinite(norm):
            return Quat(self.w / norm, self.x / norm, self.y / norm, self.z / norm)
        return Quat(1.0, 0.0, 0.0, 0.0)

    def rotate(self, v):
        u = self.vector_part()
        twice_u_cross_v = u.cross(v) * 2.0
        return v + twice_u_cross_v * self.w + u.cross(twice_u_cross_v)

    def conjugate(self):
        return Quat(self.w, -self.x, -self.y, -self.z)

    def to_matrix(self):
        w, x, y, z = self.w, self.x, self.y, self.z
        return [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]

    def __mul__(self, other):
        a = self.vector_part()
        b = other.vector_part()
        vector = b * self.w + a * other.w + a.cross(b)
        return Quat(self.w * other.w - a.dot(b), vector.x, vector.y, vector.z)


IDENTITY_ROTATION = Quat(1.0, 0.0, 0.0, 0.0)


class Transform:
    __slots__ = ("translation", "rotation")

    def __init__(self, translation=ZERO, rotation=IDENTITY_ROTATION):
        self.translation = translation
        self.rotation = rotation

    def __repr__(self):
        return "Transform(translation={!r}, rotation={!r})".format(self.translation, self.rotation)

    def __eq__(self, other):
        return isinstance(other, Transform) and self.translation == other.translation and self.rotation == other.rotation

    @classmethod
    def from_xyz_rpy(cls, xyz, rpy):
        return cls(xyz, Quat.from_rpy(rpy.x, rpy.y, rpy.z))

    def compose(self, child):
        return Transform(
            self.translation + self.rotation.rotate(child.translation),
            (self.rotation * child.rotation).normalized(),
        )

    def apply(self, point):
        return self.translation + self.rotation.rotate(point)

    def inverse(self):
        inverse_rotation = self.rotation.conjugate()
        return Transform(inverse_rotation.rotate(self.translation) * -1.0, inverse_rotation)

    def to_column_major(self):
        r = self.rotation.to_matrix()
        t = self.translation
        return [
            r[0][0], r[1][0], r[2][0], 0.0,
            r[0][1], r[1][1], r[2][1], 0.0,
            r[0][2], r[1][2], r[2][2], 0.0,
            t.x, t.y, t.z, 1.0,
        ]


IDENTITY = Transform()
