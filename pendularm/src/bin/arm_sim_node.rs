//! The Pendularm live-simulation node: runs the periodic physics/control
//! loop, publishes `/joint_states`, applies `/joint_trajectory` setpoints,
//! serves every `/arm_sim/*`, `/pid_controller/*`, `/ik/*`, `/ik_action/*`,
//! and `/ik_trial/*` service, and publishes IK-action feedback/results and
//! the trial harness's periodic status.

use pendularm::json::Json;
use pendularm::nodes::client::NodeClient;
use pendularm::pendularm::arm::Arm;
use pendularm::pendularm::ik_action::IkAction;
use pendularm::pendularm::ik_trial::IkTrial;
use pendularm::pendularm::rng::Rng;
use pendularm::pendularm::{arm_service, ik_action_service, ik_service, ik_trial_service, integration_service};
use std::io::Write;
use std::net::TcpStream;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const ADDR: &str = "127.0.0.1:9095";
/// A reference publish rate for `/joint_states`; the contract does not
/// require exactly 60 Hz, only that publishing is continuous and periodic.
const CONTROL_HZ: f64 = 60.0;

const ARM_CONTROL_SERVICES: [&str; 6] = [
    "/arm_sim/set_params",
    "/arm_sim/set_integrator",
    "/arm_sim/pause",
    "/arm_sim/reset",
    "/pid_controller/enable",
    "/pid_controller/set_gains",
];

/// Not part of the Project 2 grading contract; see `Arm::apply_impulse`.
/// Advertised separately so the extension is easy to spot and strip.
const VISUALIZER_ONLY_SERVICES: [&str; 2] = ["/arm_sim/apply_force", "/arm_sim/set_effort_limit"];

const IK_TRIAL_SERVICES: [&str; 3] = ["/ik_trial/start", "/ik_trial/skip", "/ik_trial/stop"];

/// Everything the control loop and the message loop share, behind one lock
/// so a physics tick and an `/ik_action`/`/ik_trial` update always see a
/// consistent arm/goal/trial pairing.
struct SimState {
    arm: Arm,
    ik_action: IkAction,
    ik_trial: IkTrial,
    rng: Rng,
}

fn main() {
    let links = match std::env::var("ARM_SIM_LINKS").as_deref() { Ok("3") => 3, _ => 2 };
    let state = Arc::new(Mutex::new(SimState { arm: Arm::new(links), ik_action: IkAction::new(), ik_trial: IkTrial::new(), rng: Rng::from_entropy() }));

    let client = NodeClient::connect(ADDR, "arm_sim", Duration::from_secs(3), Duration::from_secs(5));
    client.advertise_service("/arm_sim/integration_step", "pendularm/IntegrationStep");
    client.advertise_service("/ik/solve", "pendularm/IkSolve");
    client.advertise_service("/ik_action/send_goal", "pendularm/IkActionSendGoal");
    client.advertise_service("/ik_action/cancel_goal", "pendularm/IkActionCancelGoal");
    for service in ARM_CONTROL_SERVICES {
        client.advertise_service(service, "pendularm/ArmControl");
    }
    for service in VISUALIZER_ONLY_SERVICES {
        client.advertise_service(service, "pendularm/ArmControl");
    }
    for service in IK_TRIAL_SERVICES {
        client.advertise_service(service, "pendularm/IkTrialControl");
    }
    client.advertise_topic("/joint_states", "sensor_msgs/JointState");
    client.advertise_topic("/joint_trajectory", "trajectory_msgs/JointTrajectory");
    client.advertise_topic("/ik_action/feedback", "pendularm/IkActionFeedback");
    client.advertise_topic("/ik_action/result", "pendularm/IkActionResult");
    client.advertise_topic("/ik_trial/status", "pendularm/IkTrialStatus");
    client.subscribe("/joint_trajectory", "trajectory_msgs/JointTrajectory");

    spawn_control_loop(state.clone(), client.writer());
    run_message_loop(client, state);
}

/// Ticks the arm, publishes `/joint_states`, updates any active IK action
/// (publishing feedback and, on conclusion, a result), and drives the trial
/// harness from that same outcome -- all on its own thread so the
/// physics/publish rate stays steady regardless of how often service calls
/// or trajectory messages arrive on the blocking read loop below.
fn spawn_control_loop(state: Arc<Mutex<SimState>>, writer: Arc<Mutex<TcpStream>>) {
    thread::spawn(move || {
        let period = Duration::from_secs_f64(1.0 / CONTROL_HZ);
        let mut next_tick = Instant::now();
        let mut last_tick = next_tick;
        loop {
            let mut payloads = Vec::new();
            {
                let mut state = state.lock().unwrap();
                let now = Instant::now();
                state.arm.run_for((now - last_tick).as_secs_f64());
                last_tick = now;
                payloads.push(NodeClient::publish_message("/joint_states", &arm_service::joint_states_message(&state.arm)));

                let SimState { arm, ik_action, ik_trial, rng } = &mut *state;
                let action_outcome = ik_action.tick(&arm.params.lengths, &arm.position, arm.time);
                if let Some((feedback, result)) = &action_outcome {
                    payloads.push(NodeClient::publish_message("/ik_action/feedback", &ik_action_service::feedback_message(feedback)));
                    if let Some(result) = result {
                        payloads.push(NodeClient::publish_message("/ik_action/result", &ik_action_service::result_message(result)));
                    }
                }

                let outcome_ref = action_outcome.as_ref().map(|(feedback, result)| (feedback, result.as_ref()));
                let (trial_publishes, status) = ik_trial_service::tick(arm, ik_action, ik_trial, rng, outcome_ref);
                for (topic, payload) in trial_publishes {
                    payloads.push(NodeClient::publish_message(topic, &payload));
                }
                payloads.push(NodeClient::publish_message("/ik_trial/status", &status));
            }
            let mut stream = writer.lock().unwrap();
            for payload in &payloads {
                if writeln!(stream, "{}", payload).is_err() {
                    return;
                }
            }
            if stream.flush().is_err() {
                return;
            }
            drop(stream);
            next_tick += period;
            let now = Instant::now();
            if next_tick > now {
                thread::sleep(next_tick - now);
            } else {
                next_tick = now;
            }
        }
    });
}

fn run_message_loop(mut client: NodeClient, state: Arc<Mutex<SimState>>) {
    while let Some(message) = client.next_message() {
        match message.get("op").and_then(Json::as_str) {
            Some("call_service") => handle_service_call(&client, &state, &message),
            Some("publish") if message.get("topic").and_then(Json::as_str) == Some("/joint_trajectory") => {
                if let Some(payload) = message.get("msg") {
                    arm_service::apply_joint_trajectory(&mut state.lock().unwrap().arm, payload);
                }
            }
            _ => {}
        }
    }
}

fn handle_service_call(client: &NodeClient, state: &Arc<Mutex<SimState>>, message: &Json) {
    let Some(service) = message.get("service").and_then(Json::as_str) else { return };
    let args = message.get("args").cloned().unwrap_or(Json::Object(vec![]));
    let call_id = message.get("id").cloned().unwrap_or(Json::Null);

    if service == "/arm_sim/integration_step" {
        let response = integration_service::handle(&args);
        client.service_response(service, call_id, response.result, response.status, response.values);
        return;
    }

    let mut state = state.lock().unwrap();
    let outcome = match service {
        "/ik/solve" => {
            let response = ik_service::handle(&state.arm, &args);
            client.service_response(service, call_id, response.result, response.status, response.values);
            return;
        }
        "/ik_action/send_goal" => {
            let SimState { arm, ik_action, .. } = &mut *state;
            Some(ik_action_service::handle_send_goal(arm, ik_action, &args))
        }
        "/ik_action/cancel_goal" => {
            let SimState { arm, ik_action, .. } = &mut *state;
            Some(ik_action_service::handle_cancel_goal(arm, ik_action, &args))
        }
        "/ik_trial/start" => {
            let SimState { arm, ik_action, ik_trial, rng } = &mut *state;
            Some(ik_trial_service::handle_start(arm, ik_action, ik_trial, rng, &args))
        }
        "/ik_trial/skip" => {
            let SimState { arm, ik_action, ik_trial, rng } = &mut *state;
            Some(ik_trial_service::handle_skip(arm, ik_action, ik_trial, rng, &args))
        }
        "/ik_trial/stop" => {
            let SimState { arm, ik_action, ik_trial, .. } = &mut *state;
            Some(ik_trial_service::handle_stop(arm, ik_action, ik_trial, &args))
        }
        _ => None,
    };
    if let Some(outcome) = outcome {
        // Publish first: the broker relays these to subscribers before it
        // forwards the response, so a caller already holds e.g. the
        // preempted goal's `/ik_action/result` when its call returns.
        for (topic, payload) in outcome.publishes {
            client.publish(topic, &payload);
        }
        client.service_response(service, call_id, outcome.response.result, outcome.response.status, outcome.response.values);
        return;
    }

    if let Some(response) = arm_service::handle(&mut state.arm, service, &args) {
        client.service_response(service, call_id, response.result, response.status, response.values);
    }
}
