use crate::transform::{Mat3, Quat, Vec3};

const NEAR_HALF_TURN_COSINE: f64 = -0.999_999;

pub fn quaternion_matrix(x: f64, y: f64, z: f64, w: f64) -> Mat3 {
    Quat::new(w, x, y, z).normalized().to_matrix()
}

pub fn multiply(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

pub fn transpose(m: &Mat3) -> Mat3 {
    [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]]
}

fn skew_part(m: &Mat3) -> Vec3 {
    Vec3::new(m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1])
}

fn half_trace_cosine(m: &Mat3) -> f64 {
    (m[0][0] + m[1][1] + m[2][2] - 1.0) / 2.0
}

pub fn angle(m: &Mat3) -> f64 {
    (skew_part(m).norm() / 2.0).atan2(half_trace_cosine(m))
}

pub fn rotation_vector(m: &Mat3) -> Vec3 {
    let theta = angle(m);
    let v = skew_part(m);
    let v_norm = v.norm();
    let cosine = half_trace_cosine(m);
    if cosine > NEAR_HALF_TURN_COSINE {
        return if v_norm == 0.0 { Vec3::ZERO } else { v * (theta / v_norm) };
    }
    half_turn_axis(m, cosine.max(-1.0), v) * theta
}

fn half_turn_axis(m: &Mat3, cosine: f64, v: Vec3) -> Vec3 {
    let scale = 1.0 - cosine;
    let outer = |r: usize, c: usize| ((m[r][c] + m[c][r]) / 2.0 - if r == c { cosine } else { 0.0 }) / scale;
    let pivot = (0..3).fold(0, |best, k| if outer(k, k) > outer(best, best) { k } else { best });
    let column = Vec3::new(outer(0, pivot), outer(1, pivot), outer(2, pivot));
    let axis = column.normalized().unwrap_or(Vec3::new(1.0, 0.0, 0.0));
    if axis.dot(v) < 0.0 {
        axis * -1.0
    } else {
        axis
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn about(axis: Vec3, angle: f64) -> Mat3 {
        Quat::from_axis_angle(axis.normalized().unwrap(), angle).to_matrix()
    }

    fn assert_vec_close(actual: Vec3, expected: Vec3, tolerance: f64) {
        assert!((actual - expected).norm() < tolerance, "{actual:?} != {expected:?}");
    }

    #[test]
    fn angle_and_vector_recover_axis_angle() {
        let axis = Vec3::new(0.3, -0.5, 0.8).normalized().unwrap();
        for theta in [0.0, 1e-9, 0.4, 1.7, 3.0, PI - 1e-4] {
            let m = about(axis, theta);
            assert!((angle(&m) - theta).abs() < 1e-9, "{theta}");
            assert_vec_close(rotation_vector(&m), axis * theta, 1e-8);
        }
    }

    #[test]
    fn half_turns_give_a_unit_axis_of_either_sign() {
        for axis in [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.6, 0.8), Vec3::new(1.0, 1.0, 1.0)] {
            let unit = axis.normalized().unwrap();
            let vector = rotation_vector(&about(unit, PI));
            assert!((vector.norm() - PI).abs() < 1e-9);
            assert!((vector.dot(unit).abs() - PI).abs() < 1e-6, "{vector:?}");
        }
    }

    #[test]
    fn quaternion_matrix_uses_xyzw_order() {
        let half = (PI / 4.0).sin();
        let m = quaternion_matrix(0.0, 0.0, half, half);
        assert_vec_close(Vec3::new(m[0][0], m[1][0], m[2][0]), Vec3::new(0.0, 1.0, 0.0), 1e-12);
        let product = multiply(&m, &transpose(&m));
        assert!((angle(&product)).abs() < 1e-12);
    }
}
