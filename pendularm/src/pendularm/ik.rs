//! Closed-form planar inverse kinematics.
//!
//! Pure geometry: no JSON, no sockets, and no `Arm` state. Callers must pass
//! current link lengths on every call, which keeps parameter freshness a
//! caller responsibility rather than something this module could get wrong
//! by caching.

use crate::pendularm::arm::absolute_angles;

/// Absorbs floating-point rounding at exact reach boundaries, which the
/// contract requires treating as reachable.
const REACH_EPSILON: f64 = 1e-9;

/// Solves for `lengths.len()` (2 or 3) relative joint angles placing the
/// end effector at `(x, y)`. `phi`, the end-effector's absolute
/// orientation, is used only for 3 links (wrist decoupling); it is ignored
/// for 2, where orientation is not an independent degree of freedom. A
/// 3-link solve with `phi` omitted treats orientation as free and picks one
/// that makes the position reachable (see [`free_orientation`]).
pub fn solve(lengths: &[f64], x: f64, y: f64, phi: Option<f64>) -> Result<Vec<f64>, &'static str> {
    if !x.is_finite() || !y.is_finite() {
        return Err("'x' and 'y' must be finite numbers");
    }
    match lengths.len() {
        2 => {
            let (q1, q2) = two_link(lengths[0], lengths[1], x, y)?;
            Ok(vec![q1, q2])
        }
        3 => {
            let phi = match phi {
                Some(phi) => phi,
                None => free_orientation(lengths, x, y)?,
            };
            if !phi.is_finite() {
                return Err("'phi' must be a finite number");
            }
            let wrist_x = x - lengths[2] * phi.cos();
            let wrist_y = y - lengths[2] * phi.sin();
            let (q1, q2) = two_link(lengths[0], lengths[1], wrist_x, wrist_y)?;
            Ok(vec![q1, q2, phi - (q1 + q2)])
        }
        _ => Err("arm must have two or three links"),
    }
}

/// A closed-form `phi` placing the 3-link wrist inside the first two links'
/// annulus, for a position-only request. The wrist sits at distance
/// `d^2 = r^2 + l3^2 - 2 r l3 cos(phi - theta)` from the base, so choose the
/// middle of the distances both the annulus and link 3 allow, then invert.
fn free_orientation(lengths: &[f64], x: f64, y: f64) -> Result<f64, &'static str> {
    let (l1, l2, l3) = (lengths[0], lengths[1], lengths[2]);
    let r = x.hypot(y);
    if r > l1 + l2 + l3 + REACH_EPSILON {
        return Err("target is beyond the arm's full extension");
    }
    let low = (l1 - l2).abs().max((r - l3).abs());
    let high = (l1 + l2).min(r + l3);
    if low > high + REACH_EPSILON {
        return Err("target is closer than the arm can fold to");
    }
    let theta = y.atan2(x);
    if r < REACH_EPSILON {
        return Ok(theta);
    }
    let d = 0.5 * (low + high);
    let cos_offset = ((r * r + l3 * l3 - d * d) / (2.0 * r * l3)).clamp(-1.0, 1.0);
    Ok(theta + cos_offset.acos())
}

/// The Law-of-Cosines/atan2 closed form for a 2-link planar chain reaching
/// `(x, y)` from the base. Picks the `q2 >= 0` elbow configuration; the
/// contract only requires that FK round-trips to the requested pose, and
/// either elbow satisfies that.
fn two_link(l1: f64, l2: f64, x: f64, y: f64) -> Result<(f64, f64), &'static str> {
    let distance_squared = x * x + y * y;
    let distance = distance_squared.sqrt();
    let max_reach = l1 + l2;
    let min_reach = (l1 - l2).abs();
    if distance > max_reach + REACH_EPSILON {
        return Err("target is beyond the arm's full extension");
    }
    if distance < min_reach - REACH_EPSILON {
        return Err("target is closer than the arm can fold to");
    }
    let cos_q2 = ((distance_squared - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)).clamp(-1.0, 1.0);
    let q2 = cos_q2.acos();
    let q1 = y.atan2(x) - (l2 * q2.sin()).atan2(l1 + l2 * q2.cos());
    Ok((q1, q2))
}

/// Forward kinematics for the same absolute-angle convention as
/// [`solve`]: `x = sum(l_i cos(phi_i))`, `y = sum(l_i sin(phi_i))`. Used to
/// round-trip-verify IK answers.
pub fn forward_kinematics(lengths: &[f64], q: &[f64]) -> (f64, f64) {
    let phi = absolute_angles(q);
    let x = lengths.iter().zip(&phi).map(|(l, a)| l * a.cos()).sum();
    let y = lengths.iter().zip(&phi).map(|(l, a)| l * a.sin()).sum();
    (x, y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn assert_round_trip(lengths: &[f64], x: f64, y: f64, phi: Option<f64>) {
        let q = solve(lengths, x, y, phi).unwrap_or_else(|e| panic!("({x},{y},{phi:?}) with {lengths:?} rejected: {e}"));
        assert_eq!(q.len(), lengths.len());
        let (fx, fy) = forward_kinematics(lengths, &q);
        assert!((fx - x).abs() < 1e-9 && (fy - y).abs() < 1e-9, "FK({q:?}) = ({fx},{fy}), wanted ({x},{y})");
        if let (Some(phi), 3) = (phi, lengths.len()) {
            let heading: f64 = q.iter().sum();
            assert!(((heading - phi).sin()).abs() < 1e-9 && (heading - phi).cos() > 0.0, "heading {heading} vs phi {phi}");
        }
    }

    #[test]
    fn solutions_round_trip_through_forward_kinematics_for_2_and_3_links() {
        for lengths in [vec![1.3, 0.7], vec![1.0, 1.0], vec![1.1, 0.6, 0.4], vec![0.5, 0.9, 0.3]] {
            for a in 0..12 {
                for b in 0..12 {
                    for c in [0, 5] {
                        let q = [a as f64 * PI / 6.0, b as f64 * PI / 6.0 + 0.1, c as f64 * 0.7][..lengths.len()].to_vec();
                        let (x, y) = forward_kinematics(&lengths, &q);
                        let phi = (lengths.len() == 3).then(|| q.iter().sum());
                        assert_round_trip(&lengths, x, y, phi);
                        // Position-only requests: 2 links ignore phi, 3 links pick one.
                        assert_round_trip(&lengths, x, y, None);
                        if lengths.len() == 2 {
                            assert_round_trip(&lengths, x, y, Some(123.0));
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn reach_limits_are_exact_and_unreachable_targets_are_rejected() {
        let (l1, l2) = (1.5, 0.5);
        for angle in [0.0, 0.3, 2.0, -2.5] {
            let (c, s) = (f64::cos(angle), f64::sin(angle));
            assert_round_trip(&[l1, l2], (l1 + l2) * c, (l1 + l2) * s, None);
            assert_round_trip(&[l1, l2], (l1 - l2) * c, (l1 - l2) * s, None);
            assert!(solve(&[l1, l2], 2.001 * c, 2.001 * s, None).is_err(), "beyond full extension");
            assert!(solve(&[l1, l2], 0.999 * c, 0.999 * s, None).is_err(), "inside |l1 - l2|");
            // 3 links: the fully extended pose, reached only along phi = angle.
            let lengths = [0.7, 0.5, 0.8];
            assert_round_trip(&lengths, 2.0 * c, 2.0 * s, Some(angle));
            assert_round_trip(&lengths, 2.0 * c, 2.0 * s, None);
            assert!(solve(&lengths, 2.01 * c, 2.01 * s, None).is_err());
            // Within total reach, but phi pushes the wrist past l1 + l2.
            assert!(solve(&lengths, 1.9 * c, 1.9 * s, Some(angle + PI)).is_err());
        }
        assert_round_trip(&[1.0, 1.0], 0.0, 0.0, None);
        assert!(solve(&[1.0, 1.0], f64::NAN, 0.0, None).is_err());
        assert!(solve(&[1.0, 1.0, 1.0], 1.0, 0.0, Some(f64::INFINITY)).is_err());
    }
}
