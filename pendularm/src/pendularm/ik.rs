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
/// 3-link solve with `phi` omitted defaults it to `0.0`, since the request
/// schema marks the field optional even though only the 3-link case reads
/// it.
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
            let phi = phi.unwrap_or(0.0);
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

    fn near(actual: f64, expected: f64, tolerance: f64) {
        assert!((actual - expected).abs() <= tolerance, "expected {expected}, got {actual}");
    }

    #[test]
    fn two_link_round_trips_through_forward_kinematics_over_a_grid_of_targets() {
        let lengths = [1.3, 0.7];
        for q1_deg in (0..360).step_by(15) {
            for q2_deg in (0..360).step_by(15) {
                let q = [((q1_deg as f64) * PI / 180.0), ((q2_deg as f64) * PI / 180.0)];
                let (x, y) = forward_kinematics(&lengths, &q);
                let solved = solve(&lengths, x, y, None).unwrap_or_else(|e| panic!("target ({x},{y}) from q={q:?} rejected: {e}"));
                let (fx, fy) = forward_kinematics(&lengths, &solved);
                near(fx, x, 1e-9);
                near(fy, y, 1e-9);
            }
        }
    }

    #[test]
    fn three_link_round_trips_through_forward_kinematics_over_a_grid_of_targets() {
        let lengths = [1.1, 0.6, 0.4];
        for q1_deg in (0..360).step_by(45) {
            for q2_deg in (0..360).step_by(45) {
                for q3_deg in (0..360).step_by(90) {
                    let q = [(q1_deg as f64) * PI / 180.0, (q2_deg as f64) * PI / 180.0, (q3_deg as f64) * PI / 180.0];
                    let (x, y) = forward_kinematics(&lengths, &q);
                    let phi = q[0] + q[1] + q[2];
                    let solved = solve(&lengths, x, y, Some(phi)).unwrap_or_else(|e| panic!("target ({x},{y},{phi}) from q={q:?} rejected: {e}"));
                    let (fx, fy) = forward_kinematics(&lengths, &solved);
                    near(fx, x, 1e-9);
                    near(fy, y, 1e-9);
                    near(solved[0] + solved[1] + solved[2], phi, 1e-9);
                }
            }
        }
    }

    #[test]
    fn exact_reach_boundaries_are_reachable() {
        let lengths = [1.0, 1.0];
        assert!(solve(&lengths, 2.0, 0.0, None).is_ok(), "max reach (l1+l2) must be reachable");
        assert!(solve(&lengths, 0.0, 0.0, None).is_ok(), "min reach (|l1-l2|=0) must be reachable");
        let lengths = [1.5, 0.5];
        assert!(solve(&lengths, 1.0, 0.0, None).is_ok(), "min reach |l1-l2| must be reachable");
    }

    #[test]
    fn out_of_reach_targets_are_rejected() {
        let lengths = [1.0, 1.0];
        assert!(solve(&lengths, 2.1, 0.0, None).is_err(), "beyond full extension must be rejected");
        let lengths = [1.5, 0.5];
        assert!(solve(&lengths, 0.5, 0.0, None).is_err(), "inside |l1-l2| must be rejected");
    }

    #[test]
    fn three_link_wrist_out_of_reach_is_rejected_even_when_xy_alone_would_be_in_range() {
        // Naive sum-of-lengths extension is 2.0, and x=1.9 sits inside that.
        // But phi=pi points link 3 in -x, so the *wrist* (end effector minus
        // link 3's contribution) sits at x=2.7 -- outside l1+l2=1.2 -- which
        // only the wrist-reach check catches.
        let lengths = [0.7, 0.5, 0.8];
        let result = solve(&lengths, 1.9, 0.0, Some(PI));
        assert!(result.is_err(), "expected the wrist-reach check to reject this target, got {result:?}");
    }

    #[test]
    fn omitted_phi_defaults_to_zero_for_three_links() {
        let lengths = [1.0, 0.6, 0.3];
        let with_default = solve(&lengths, 1.5, 0.0, None).unwrap();
        let with_explicit_zero = solve(&lengths, 1.5, 0.0, Some(0.0)).unwrap();
        assert_eq!(with_default, with_explicit_zero);
    }

    #[test]
    fn rejects_non_finite_inputs() {
        let lengths = [1.0, 1.0];
        assert!(solve(&lengths, f64::NAN, 0.0, None).is_err());
        assert!(solve(&lengths, 0.0, f64::INFINITY, None).is_err());
        assert!(solve(&[1.0, 1.0, 1.0], 1.0, 0.0, Some(f64::NAN)).is_err());
    }
}
