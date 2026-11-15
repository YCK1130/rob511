use crate::chain::{Chain, ChainPose};
use crate::linalg::{add_to_diagonal, column_dots, column_gram, pseudo_solve};
use crate::rotation::{angle, multiply, rotation_vector, transpose};
use crate::transform::{Mat3, Vec3};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    JacobianTranspose,
    JacobianPseudoinverse,
}

impl Method {
    pub fn parse(text: &str) -> Option<Method> {
        match text {
            "JacobianTranspose" => Some(Method::JacobianTranspose),
            "JacobianPseudoinverse" => Some(Method::JacobianPseudoinverse),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub position: Vec3,
    pub rotation: Mat3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepSettings {
    pub method: Method,
    pub step_length: f64,
    pub damping: f64,
    pub position_only: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tolerances {
    pub position: f64,
    pub orientation: f64,
    pub max_iterations: u64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseError {
    pub position: f64,
    pub orientation: Option<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Solution {
    pub configuration: Vec<f64>,
    pub converged: bool,
    pub error: PoseError,
    pub iterations: u64,
}

fn error_vector(pose: &ChainPose, target: &Target, position_only: bool) -> Vec<f64> {
    let e = target.position - pose.end.translation;
    if position_only {
        return vec![e.x, e.y, e.z];
    }
    let rotation = rotation_vector(&multiply(&target.rotation, &transpose(&pose.end.rotation.to_matrix())));
    vec![e.x, e.y, e.z, rotation.x, rotation.y, rotation.z]
}

pub fn pose_error(pose: &ChainPose, target: &Target, position_only: bool) -> PoseError {
    let position = (target.position - pose.end.translation).norm();
    let orientation = (!position_only).then(|| angle(&multiply(&transpose(&target.rotation), &pose.end.rotation.to_matrix())));
    PoseError { position, orientation }
}

pub fn step(chain: &Chain, q: &[f64], target: &Target, settings: &StepSettings) -> Vec<f64> {
    let pose = chain.pose(q);
    let error = error_vector(&pose, target, settings.position_only);
    let width = error.len();
    let columns: Vec<Vec<f64>> = chain.jacobian(q).iter().map(|column| column[..width].to_vec()).collect();
    let direction = match settings.method {
        Method::JacobianTranspose => column_dots(&columns, &error),
        Method::JacobianPseudoinverse => {
            let system = add_to_diagonal(column_gram(&columns, width), settings.damping * settings.damping);
            column_dots(&columns, &pseudo_solve(system, &error))
        }
    };
    q.iter().zip(direction).map(|(value, delta)| value + settings.step_length * delta).collect()
}

fn within(error: &PoseError, tolerances: &Tolerances) -> bool {
    error.position < tolerances.position && error.orientation.map_or(true, |orientation| orientation < tolerances.orientation)
}

pub fn solve(chain: &Chain, start: &[f64], target: &Target, settings: &StepSettings, tolerances: &Tolerances) -> Solution {
    let mut q = start.to_vec();
    chain.clamp(&mut q);
    let mut iterations = 0;
    loop {
        let error = pose_error(&chain.pose(&q), target, settings.position_only);
        let converged = within(&error, tolerances);
        if converged || iterations >= tolerances.max_iterations {
            return Solution { configuration: q, converged, error, iterations };
        }
        let mut next = step(chain, &q, target, settings);
        chain.clamp(&mut next);
        iterations += 1;
        if next == q {
            return Solution { configuration: q, converged: false, error, iterations };
        }
        q = next;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rotation::quaternion_matrix;
    use crate::urdf::parse_robot;

    const IDENTITY: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    const TWO_LINK: &str = r#"<robot><link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
      <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
      <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
      <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/><origin xyz="1 0 0"/></joint></robot>"#;

    fn spatial_arm() -> Chain {
        let mut body = String::from(r#"<robot><link name="l0"/>"#);
        let axes = ["0 0 1", "0 1 0", "1 0 0", "0 1 0", "0 0 1", "0 1 0", "1 0 0"];
        for (index, axis) in axes.iter().enumerate() {
            body += &format!(
                r#"<link name="l{child}"/><joint name="j{index}" type="revolute"><parent link="l{index}"/><child link="l{child}"/><origin xyz="0 0.05 0.3" rpy="0.1 0 0"/><axis xyz="{axis}"/><limit lower="-3" upper="3"/></joint>"#,
                child = index + 1
            );
        }
        body += "</robot>";
        let robot = parse_robot(&body).unwrap();
        Chain::to_link(&robot, robot.links.len() - 1)
    }

    fn two_link() -> Chain {
        let robot = parse_robot(TWO_LINK).unwrap();
        Chain::to_link(&robot, 3)
    }

    fn settings(method: Method, step_length: f64, damping: f64, position_only: bool) -> StepSettings {
        StepSettings { method, step_length, damping, position_only }
    }

    fn target(x: f64, y: f64, z: f64) -> Target {
        Target { position: Vec3::new(x, y, z), rotation: IDENTITY }
    }

    #[test]
    fn transpose_step_matches_hand_calculation() {
        let next = step(&two_link(), &[0.0, 0.0], &target(1.8, 0.5, 0.0), &settings(Method::JacobianTranspose, 0.1, 0.0, true));
        assert!((next[0] - 0.1 * 1.0).abs() < 1e-12 && (next[1] - 0.1 * 0.5).abs() < 1e-12, "{next:?}");
    }

    #[test]
    fn damped_step_matches_the_closed_form() {
        let lambda: f64 = 0.5;
        let next = step(&two_link(), &[0.0, 0.0], &target(1.8, 0.5, 0.0), &settings(Method::JacobianPseudoinverse, 1.0, lambda, true));
        let along_y = 0.5 / (5.0 + lambda * lambda);
        assert!((next[0] - 2.0 * along_y).abs() < 1e-12 && (next[1] - along_y).abs() < 1e-12, "{next:?}");
    }

    #[test]
    fn position_solves_converge_honestly_with_both_methods() {
        let chain = spatial_arm();
        let goal = chain.pose(&[0.3, -0.4, 0.5, 0.6, -0.2, 0.3, 0.1]).end.translation;
        for method in [Method::JacobianTranspose, Method::JacobianPseudoinverse] {
            let tolerances = Tolerances { position: 1e-4, orientation: 1e-3, max_iterations: 5000 };
            let solution = solve(&chain, &[0.0; 7], &Target { position: goal, rotation: IDENTITY }, &settings(method, 0.5, 0.01, true), &tolerances);
            assert!(solution.converged, "{method:?} {solution:?}");
            assert!((chain.pose(&solution.configuration).end.translation - goal).norm() < 1e-4);
            assert_eq!(solution.error.orientation, None);
        }
    }

    #[test]
    fn full_pose_solves_reach_both_tolerances() {
        let chain = spatial_arm();
        let wanted = chain.pose(&[0.2, -0.5, 0.4, 0.7, -0.3, 0.2, 0.4]).end;
        let goal = Target { position: wanted.translation, rotation: wanted.rotation.to_matrix() };
        let tolerances = Tolerances { position: 1e-4, orientation: 1e-3, max_iterations: 2000 };
        let solution = solve(&chain, &[0.0; 7], &goal, &settings(Method::JacobianPseudoinverse, 1.0, 0.05, false), &tolerances);
        assert!(solution.converged, "{solution:?}");
        assert!(solution.error.orientation.unwrap() < 1e-3);
    }

    #[test]
    fn unreachable_targets_stay_within_limits_and_report_failure() {
        let chain = two_link();
        let tolerances = Tolerances { position: 1e-3, orientation: 1e-3, max_iterations: 300 };
        let solution = solve(&chain, &[0.1, 0.1], &target(5.0, 5.0, 0.0), &settings(Method::JacobianPseudoinverse, 0.5, 0.1, true), &tolerances);
        assert!(!solution.converged);
        assert!((solution.error.position - (target(5.0, 5.0, 0.0).position - chain.pose(&solution.configuration).end.translation).norm()).abs() < 1e-12);
        assert!(solution.configuration.iter().all(|q| q.abs() <= 3.0));
    }

    #[test]
    fn a_target_already_reached_takes_no_steps() {
        let chain = two_link();
        let tolerances = Tolerances { position: 1e-6, orientation: 1e-3, max_iterations: 10 };
        let goal = Target { position: Vec3::new(2.0, 0.0, 0.0), rotation: quaternion_matrix(0.0, 0.0, 0.0, 1.0) };
        let solution = solve(&chain, &[0.0, 0.0], &goal, &settings(Method::JacobianTranspose, 0.1, 0.0, false), &tolerances);
        assert!(solution.converged && solution.iterations == 0);
        assert_eq!(solution.error.orientation, Some(0.0));
    }
}
