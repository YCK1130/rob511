//! The `ik_action` node: serves `/ik_action/send_goal` and
//! `/ik_action/cancel_goal`, driving the arm toward IK-solved targets.
//!
//! A goal is solved through `/ik/solve` and commanded on `/joint_trajectory`;
//! convergence is tracked against `/joint_states`, whose `header.stamp`
//! supplies the simulation clock for `success_hold`. Each `/joint_states`
//! message is one control tick: it publishes `/ik_action/feedback` while a
//! goal is active, and `/ik_action/result` when it concludes.

pub mod services;

use crate::ik_action::{IkAction, Target};
use crate::json::Json;
use crate::nodes::arm_sim_node::{self, services::parse_joint_state};
use crate::nodes::client::{Inbound, NodeClient, CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use crate::nodes::ik_node;
use crate::services::{err, ServiceResult};

#[derive(Default)]
struct State {
    action: IkAction,
    /// Latest `/joint_states` positions and simulation time.
    joints: Option<(Vec<f64>, f64)>,
    /// Link lengths as of the most recent `send_goal`, which re-reads them;
    /// used to measure the active goal's distance each tick.
    lengths: Vec<f64>,
}

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "ik_action", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_topic("/joint_trajectory", "trajectory_msgs/JointTrajectory");
    client.advertise_topic("/ik_action/feedback", "pendularm/IkActionFeedback");
    client.advertise_topic("/ik_action/result", "pendularm/IkActionResult");
    client.subscribe("/joint_states", "sensor_msgs/JointState");
    // Services last: once they answer, the node's topics are wired too.
    client.advertise_service("/ik_action/send_goal", "pendularm/IkActionSendGoal");
    client.advertise_service("/ik_action/cancel_goal", "pendularm/IkActionCancelGoal");

    let mut state = State::default();
    for message in messages {
        match Inbound::from(&message) {
            Inbound::Call { service: service @ "/ik_action/send_goal", id, args } => {
                client.respond(service, id, handle_send_goal(&client, &mut state, &args));
            }
            Inbound::Call { service: service @ "/ik_action/cancel_goal", id, args } => {
                let outcome = match &state.joints {
                    Some((positions, _)) => services::cancel_goal(&mut state.action, &state.lengths, positions, &args),
                    None => err("no active goal"),
                };
                client.respond(service, id, outcome);
            }
            Inbound::Publish { topic: "/joint_states", msg } => tick(&client, &mut state, msg),
            _ => {}
        }
    }
}

/// Submits a goal through `/ik_action/send_goal`, returning its `goal_id`.
pub fn send_goal(client: &NodeClient, target: &Target, epsilon: f64, success_hold: f64) -> Result<String, String> {
    // Covers this node's own downstream calls to `arm_sim` and `ik`.
    let timeout = CALL_TIMEOUT * 3;
    let values = client.call_service("/ik_action/send_goal", services::send_goal_request(target, epsilon, success_hold), timeout)?;
    services::parse_goal_id(&values).ok_or_else(|| "/ik_action/send_goal returned no goal_id".to_string())
}

/// Cancels a goal through `/ik_action/cancel_goal`.
pub fn cancel_goal(client: &NodeClient, goal_id: &str) -> Result<(), String> {
    let args = Json::obj(vec![("goal_id", Json::String(goal_id.into()))]);
    client.call_service("/ik_action/cancel_goal", args, CALL_TIMEOUT).map(drop)
}

fn handle_send_goal(client: &NodeClient, state: &mut State, args: &Json) -> ServiceResult {
    let request = match services::parse_send_goal(args) {
        Ok(request) => request,
        Err(error) => return err(error),
    };
    let lengths = match arm_sim_node::fetch_link_lengths(client) {
        Ok(lengths) => lengths,
        Err(error) => return err(error),
    };
    // An unreachable target is rejected with /ik/solve's own reason, and the
    // active goal is left untouched.
    let Target { x, y, phi } = request.target;
    let solution = match ik_node::solve(client, x, y, phi) {
        Ok(solution) => solution,
        Err(error) => return err(error),
    };
    let Some((positions, time)) = &state.joints else { return err("no /joint_states received yet") };
    let outcome = state.action.send_goal(&lengths, positions, *time, request.target, &solution, request.options);
    state.lengths = lengths;
    services::goal_accepted(&outcome)
}

fn tick(client: &NodeClient, state: &mut State, joint_states: &Json) {
    let Some((positions, time)) = parse_joint_state(joint_states) else { return };
    if let Some((feedback, result)) = state.action.tick(&state.lengths, &positions, time) {
        client.publish("/ik_action/feedback", &services::feedback_message(&feedback));
        if let Some(result) = result {
            client.publish("/ik_action/result", &services::result_message(&result));
        }
    }
    state.joints = Some((positions, time));
}
