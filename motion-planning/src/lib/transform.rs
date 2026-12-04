use std::ops::{Add, Mul, Sub};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
    pub const UNIT_X: Vec3 = Vec3 { x: 1.0, y: 0.0, z: 0.0 };

    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Vec3 { x, y, z }
    }

    pub fn dot(self, other: Vec3) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    pub fn cross(self, other: Vec3) -> Vec3 {
        Vec3::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }

    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }

    pub fn normalized(self) -> Option<Vec3> {
        let norm = self.norm();
        (norm > 0.0 && norm.is_finite()).then(|| self * (1.0 / norm))
    }

    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    fn add(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }
}

impl Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }
}

impl Mul<f64> for Vec3 {
    type Output = Vec3;
    fn mul(self, factor: f64) -> Vec3 {
        Vec3::new(self.x * factor, self.y * factor, self.z * factor)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

pub type Mat3 = [[f64; 3]; 3];

impl Quat {
    pub const IDENTITY: Quat = Quat { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };

    pub fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Quat { w, x, y, z }
    }

    pub fn from_axis_angle(unit_axis: Vec3, angle: f64) -> Quat {
        let (sin_half, cos_half) = (angle / 2.0).sin_cos();
        Quat::new(cos_half, unit_axis.x * sin_half, unit_axis.y * sin_half, unit_axis.z * sin_half)
    }

    pub fn from_rpy(roll: f64, pitch: f64, yaw: f64) -> Quat {
        let about_x = Quat::from_axis_angle(Vec3::new(1.0, 0.0, 0.0), roll);
        let about_y = Quat::from_axis_angle(Vec3::new(0.0, 1.0, 0.0), pitch);
        let about_z = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), yaw);
        about_z * about_y * about_x
    }

    fn vector_part(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    pub fn norm(self) -> f64 {
        (self.w * self.w + self.vector_part().dot(self.vector_part())).sqrt()
    }

    pub fn normalized(self) -> Quat {
        let norm = self.norm();
        if norm > 0.0 && norm.is_finite() {
            Quat::new(self.w / norm, self.x / norm, self.y / norm, self.z / norm)
        } else {
            Quat::IDENTITY
        }
    }

    pub fn rotate(self, v: Vec3) -> Vec3 {
        let u = self.vector_part();
        let twice_u_cross_v = u.cross(v) * 2.0;
        v + twice_u_cross_v * self.w + u.cross(twice_u_cross_v)
    }

    pub fn conjugate(self) -> Quat {
        Quat::new(self.w, -self.x, -self.y, -self.z)
    }

    pub fn to_matrix(self) -> Mat3 {
        let Quat { w, x, y, z } = self;
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]
    }
}

impl Mul for Quat {
    type Output = Quat;
    fn mul(self, rhs: Quat) -> Quat {
        let (a, b) = (self.vector_part(), rhs.vector_part());
        let vector = b * self.w + a * rhs.w + a.cross(b);
        Quat::new(self.w * rhs.w - a.dot(b), vector.x, vector.y, vector.z)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform {
    pub rotation: Quat,
    pub translation: Vec3,
}

impl Transform {
    pub const IDENTITY: Transform = Transform { rotation: Quat::IDENTITY, translation: Vec3::ZERO };

    pub fn new(translation: Vec3, rotation: Quat) -> Self {
        Transform { rotation, translation }
    }

    pub fn from_translation(translation: Vec3) -> Self {
        Transform::new(translation, Quat::IDENTITY)
    }

    pub fn from_rotation(rotation: Quat) -> Self {
        Transform::new(Vec3::ZERO, rotation)
    }

    pub fn from_xyz_rpy(xyz: Vec3, rpy: Vec3) -> Self {
        Transform::new(xyz, Quat::from_rpy(rpy.x, rpy.y, rpy.z))
    }

    pub fn compose(&self, child: &Transform) -> Transform {
        Transform {
            rotation: (self.rotation * child.rotation).normalized(),
            translation: self.translation + self.rotation.rotate(child.translation),
        }
    }

    pub fn apply(&self, point: Vec3) -> Vec3 {
        self.translation + self.rotation.rotate(point)
    }

    pub fn inverse(&self) -> Transform {
        let inverse_rotation = self.rotation.conjugate();
        Transform { rotation: inverse_rotation, translation: inverse_rotation.rotate(self.translation) * -1.0 }
    }

    pub fn to_column_major(&self) -> [f64; 16] {
        let r = self.rotation.to_matrix();
        let t = self.translation;
        [
            r[0][0], r[1][0], r[2][0], 0.0,
            r[0][1], r[1][1], r[2][1], 0.0,
            r[0][2], r[1][2], r[2][2], 0.0,
            t.x, t.y, t.z, 1.0,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    const TOLERANCE: f64 = 1e-12;

    fn rx(a: f64) -> Mat3 {
        let (s, c) = a.sin_cos();
        [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
    }

    fn ry(a: f64) -> Mat3 {
        let (s, c) = a.sin_cos();
        [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    }

    fn rz(a: f64) -> Mat3 {
        let (s, c) = a.sin_cos();
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    }

    fn matmul(a: Mat3, b: Mat3) -> Mat3 {
        let mut out = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = (0..3).map(|k| a[r][k] * b[k][c]).sum();
            }
        }
        out
    }

    fn assert_matrix_eq(actual: Mat3, expected: Mat3) {
        for r in 0..3 {
            for c in 0..3 {
                assert!((actual[r][c] - expected[r][c]).abs() < TOLERANCE, "{actual:?} != {expected:?}");
            }
        }
    }

    fn assert_vec_eq(actual: Vec3, expected: Vec3) {
        assert!((actual - expected).norm() < TOLERANCE, "{actual:?} != {expected:?}");
    }

    fn assert_rotation_matrix(m: Mat3) {
        let product = matmul(m, [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]]);
        assert_matrix_eq(product, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        assert!((det - 1.0).abs() < TOLERANCE);
    }

    #[test]
    fn single_axis_rpy_matches_elementary_rotations() {
        for angle in [0.3, -1.2, FRAC_PI_2, 2.9] {
            assert_matrix_eq(Quat::from_rpy(angle, 0.0, 0.0).to_matrix(), rx(angle));
            assert_matrix_eq(Quat::from_rpy(0.0, angle, 0.0).to_matrix(), ry(angle));
            assert_matrix_eq(Quat::from_rpy(0.0, 0.0, angle).to_matrix(), rz(angle));
        }
    }

    #[test]
    fn mixed_rpy_is_fixed_axis_z_y_x() {
        let (roll, pitch, yaw) = (0.4, -0.7, 1.9);
        let expected = matmul(rz(yaw), matmul(ry(pitch), rx(roll)));
        assert_matrix_eq(Quat::from_rpy(roll, pitch, yaw).to_matrix(), expected);
    }

    #[test]
    fn rotate_agrees_with_matrix() {
        let q = Quat::from_rpy(0.4, -0.7, 1.9);
        let v = Vec3::new(0.3, -2.0, 1.5);
        let m = q.to_matrix();
        let expected = Vec3::new(
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        );
        assert_vec_eq(q.rotate(v), expected);
    }

    #[test]
    fn axis_angle_rotates_about_the_axis() {
        let axis = Vec3::new(1.0, 1.0, 0.0).normalized().unwrap();
        let q = Quat::from_axis_angle(axis, PI);
        assert_vec_eq(q.rotate(Vec3::UNIT_X), Vec3::new(0.0, 1.0, 0.0));
        assert_vec_eq(q.rotate(axis), axis);
        assert_matrix_eq(Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), 0.8).to_matrix(), rz(0.8));
    }

    #[test]
    fn compose_applies_parent_then_child() {
        let parent = Transform::new(Vec3::new(1.0, 0.0, 0.0), Quat::from_rpy(0.0, 0.0, FRAC_PI_2));
        let child = Transform::from_translation(Vec3::new(2.0, 0.0, 0.0));
        let composed = parent.compose(&child);
        assert_vec_eq(composed.translation, Vec3::new(1.0, 2.0, 0.0));
        let point = Vec3::new(0.2, -0.4, 0.9);
        assert_vec_eq(composed.apply(point), parent.apply(child.apply(point)));
    }

    #[test]
    fn compose_is_associative_and_identity_is_neutral() {
        let a = Transform::from_xyz_rpy(Vec3::new(0.1, 0.2, 0.3), Vec3::new(0.5, -0.2, 1.1));
        let b = Transform::from_xyz_rpy(Vec3::new(-1.0, 0.4, 2.0), Vec3::new(-0.3, 0.9, 0.2));
        let c = Transform::from_xyz_rpy(Vec3::new(0.0, -0.7, 0.5), Vec3::new(2.0, 0.1, -1.4));
        let left = a.compose(&b).compose(&c);
        let right = a.compose(&b.compose(&c));
        assert_vec_eq(left.translation, right.translation);
        assert_matrix_eq(left.rotation.to_matrix(), right.rotation.to_matrix());
        for neutral in [Transform::IDENTITY.compose(&a), a.compose(&Transform::IDENTITY)] {
            assert_vec_eq(neutral.translation, a.translation);
            assert_matrix_eq(neutral.rotation.to_matrix(), a.rotation.to_matrix());
        }
    }

    #[test]
    fn column_major_layout_puts_translation_last() {
        let t = Transform::from_xyz_rpy(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.0, FRAC_PI_2));
        let m = t.to_column_major();
        assert_eq!([m[12], m[13], m[14]], [1.0, 2.0, 3.0]);
        assert_eq!([m[3], m[7], m[11], m[15]], [0.0, 0.0, 0.0, 1.0]);
        let r = t.rotation.to_matrix();
        for row in 0..3 {
            for col in 0..3 {
                assert_eq!(m[4 * col + row], r[row][col]);
            }
        }
        assert!((m[1] - 1.0).abs() < TOLERANCE && (m[4] + 1.0).abs() < TOLERANCE);
    }

    #[test]
    fn rotations_near_pi_stay_unit_and_orthonormal() {
        for rpy in [(PI, 0.0, 0.0), (0.0, PI, 0.0), (0.0, 0.0, PI - 1e-9), (PI, PI, PI), (-PI, 1e-9, PI)] {
            let q = Quat::from_rpy(rpy.0, rpy.1, rpy.2);
            assert!((q.norm() - 1.0).abs() < TOLERANCE);
            assert_rotation_matrix(q.to_matrix());
        }
    }

    #[test]
    fn long_chains_stay_unit() {
        let step = Transform::from_xyz_rpy(Vec3::new(0.1, 0.0, 0.05), Vec3::new(0.31, -0.17, 0.53));
        let mut pose = Transform::IDENTITY;
        for _ in 0..10_000 {
            pose = pose.compose(&step);
        }
        assert!((pose.rotation.norm() - 1.0).abs() < 1e-12);
        assert_rotation_matrix(pose.rotation.to_matrix());
    }

    #[test]
    fn inverse_undoes_a_rigid_transform() {
        let pose = Transform::from_xyz_rpy(Vec3::new(0.3, -1.2, 2.0), Vec3::new(0.4, -0.7, 2.9));
        let point = Vec3::new(-0.5, 0.25, 1.5);
        assert_vec_eq(pose.inverse().apply(pose.apply(point)), point);
        assert_vec_eq(pose.compose(&pose.inverse()).translation, Vec3::ZERO);
    }

    #[test]
    fn zero_or_non_finite_vectors_do_not_normalize() {
        assert_eq!(Vec3::ZERO.normalized(), None);
        assert_eq!(Vec3::new(f64::NAN, 0.0, 0.0).normalized(), None);
        assert_vec_eq(Vec3::new(0.0, 0.0, 2.0).normalized().unwrap(), Vec3::new(0.0, 0.0, 1.0));
    }
}
