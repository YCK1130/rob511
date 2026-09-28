//! The `arm_sim` node: runs the periodic physics/control loop, publishes
//! `/joint_states`, applies `/joint_trajectory` setpoints, and serves every
//! `/arm_sim/*` and `/pid_controller/*` service. It knows nothing about IK;
//! the other nodes reach the arm only through these topics and services.

pub mod integration_step;
pub mod services;

use crate::arm::Arm;
use crate::json::Json;
use crate::nodes::client::{Inbound, NodeClient, CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use std::io::Write;
use std::net::TcpStream;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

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

pub fn run(server_addr: &str, links: usize) {
    let (client, messages) = NodeClient::connect(server_addr, "arm_sim", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_topic("/joint_states", "sensor_msgs/JointState");
    client.subscribe("/joint_trajectory", "trajectory_msgs/JointTrajectory");
    // Services last: once they answer, the node's topics are wired too.
    client.advertise_service("/arm_sim/integration_step", "pendularm/IntegrationStep");
    for service in ARM_CONTROL_SERVICES {
        client.advertise_service(service, "pendularm/ArmControl");
    }
    for service in VISUALIZER_ONLY_SERVICES {
        client.advertise_service(service, "pendularm/ArmControl");
    }

    let arm = Arc::new(Mutex::new(Arm::new(links)));
    spawn_control_loop(arm.clone(), client.writer());
    for message in messages {
        match Inbound::from(&message) {
            Inbound::Call { service, id, args } => {
                let outcome = if service == "/arm_sim/integration_step" {
                    Some(integration_step::handle(&args))
                } else {
                    services::handle(&mut arm.lock().unwrap(), service, &args)
                };
                if let Some(outcome) = outcome {
                    client.respond(service, id, outcome);
                }
            }
            Inbound::Publish { topic: "/joint_trajectory", msg } => {
                services::apply_joint_trajectory(&mut arm.lock().unwrap(), msg);
            }
            _ => {}
        }
    }
}

/// The arm's current link lengths, read through `/arm_sim/set_params`'s
/// empty-request query convention -- how the other nodes see the arm's
/// geometry without caching it.
pub fn fetch_link_lengths(client: &NodeClient) -> Result<Vec<f64>, String> {
    let values = client
        .call_service("/arm_sim/set_params", Json::Object(vec![]), CALL_TIMEOUT)
        .map_err(|error| format!("could not read link lengths: {}", error))?;
    services::parse_lengths(&values).ok_or_else(|| "/arm_sim/set_params returned no link lengths".to_string())
}

/// Ticks the arm and publishes `/joint_states` on its own thread, so the
/// physics/publish rate stays steady regardless of how often service calls
/// or trajectory messages arrive on the message loop.
fn spawn_control_loop(arm: Arc<Mutex<Arm>>, writer: Arc<Mutex<TcpStream>>) {
    thread::spawn(move || {
        let period = Duration::from_secs_f64(1.0 / CONTROL_HZ);
        let mut next_tick = Instant::now();
        let mut last_tick = next_tick;
        loop {
            let payload = {
                let mut arm = arm.lock().unwrap();
                let now = Instant::now();
                arm.run_for((now - last_tick).as_secs_f64());
                last_tick = now;
                NodeClient::publish_message("/joint_states", &services::joint_states_message(&arm))
            };
            let mut stream = writer.lock().unwrap();
            if writeln!(stream, "{}", payload).is_err() || stream.flush().is_err() {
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
