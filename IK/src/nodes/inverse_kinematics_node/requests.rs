use crate::chain::Chain;
use crate::ik::{Method, StepSettings, Target, Tolerances};
use crate::json::Json;
use crate::rotation::quaternion_matrix;
use crate::services::{number, optional_number};
use crate::transform::{Mat3, Vec3};
use crate::urdf::Robot;

const DEFAULT_METHOD: Method = Method::JacobianTranspose;
const DEFAULT_STEP_LENGTH: f64 = 0.1;
const DEFAULT_DAMPING: f64 = 0.0;
const DEFAULT_POSITION_ONLY: bool = true;
const IDENTITY: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

pub struct ChainRequest {
    pub chain: Chain,
    pub q: Vec<f64>,
}

pub fn chain_request(robot: &Robot, args: &Json) -> Result<ChainRequest, String> {
    let name = args.get("endeffector_frame").and_then(Json::as_str).ok_or("'endeffector_frame' must be a link name")?;
    let link = robot.links.iter().position(|link| link.name == name).ok_or_else(|| format!("'{}' is not a link of the robot", name))?;
    let chain = Chain::to_link(robot, link);
    let q = configuration(&chain, args.get("joint_state"))?;
    Ok(ChainRequest { chain, q })
}

fn configuration(chain: &Chain, joint_state: Option<&Json>) -> Result<Vec<f64>, String> {
    let malformed = "'joint_state' must be an object with 'name' and 'position' arrays";
    let state = joint_state.ok_or(malformed)?;
    let names = state.get("name").and_then(Json::as_array).ok_or(malformed)?;
    let positions = state.get("position").and_then(Json::as_array).ok_or(malformed)?;
    if names.len() != positions.len() {
        return Err(format!("joint_state has {} names but {} positions", names.len(), positions.len()));
    }
    let chain_names = chain.joint_names();
    let mut q = vec![0.0; chain.dof()];
    for (name, position) in names.iter().zip(positions) {
        let Some(name) = name.as_str() else { continue };
        let Some(index) = chain_names.iter().position(|candidate| candidate == name) else { continue };
        q[index] = position.as_f64().filter(|value| value.is_finite()).ok_or_else(|| format!("position of '{}' is not a number", name))?;
    }
    Ok(q)
}

pub fn step_settings(args: &Json) -> Result<StepSettings, String> {
    let method = match args.get("method") {
        None => DEFAULT_METHOD,
        Some(value) => value.as_str().and_then(Method::parse).ok_or("'method' must be \"JacobianTranspose\" or \"JacobianPseudoinverse\"")?,
    };
    let position_only = match args.get("ik_position_only") {
        None => DEFAULT_POSITION_ONLY,
        Some(value) => value.as_bool().ok_or("'ik_position_only' must be a boolean")?,
    };
    Ok(StepSettings {
        method,
        step_length: optional_number(args, "step_length")?.unwrap_or(DEFAULT_STEP_LENGTH),
        damping: optional_number(args, "damping")?.unwrap_or(DEFAULT_DAMPING),
        position_only,
    })
}

pub fn target(args: &Json, position_only: bool) -> Result<Target, String> {
    let pose = args.get("endeffector_pose").ok_or("'endeffector_pose' is required")?;
    let position = pose.get("position").ok_or("'endeffector_pose.position' is required")?;
    let at = |field: &str| number(position, field).map_err(|error| format!("endeffector_pose.position: {}", error));
    let position = Vec3::new(at("x")?, at("y")?, at("z")?);
    if position_only {
        return Ok(Target { position, rotation: IDENTITY });
    }
    let orientation = pose.get("orientation").ok_or("'endeffector_pose.orientation' is required")?;
    let part = |field: &str| number(orientation, field).map_err(|error| format!("endeffector_pose.orientation: {}", error));
    Ok(Target { position, rotation: quaternion_matrix(part("x")?, part("y")?, part("z")?, part("w")?) })
}

pub fn tolerances(args: &Json, position_only: bool) -> Result<Tolerances, String> {
    let orientation = if position_only { optional_number(args, "orientation_tolerance")?.unwrap_or(0.0) } else { number(args, "orientation_tolerance")? };
    let max_iterations = number(args, "max_iterations")?;
    if max_iterations < 0.0 || max_iterations.fract() != 0.0 {
        return Err("'max_iterations' must be a non-negative integer".into());
    }
    Ok(Tolerances { position: number(args, "position_tolerance")?, orientation, max_iterations: max_iterations as u64 })
}
