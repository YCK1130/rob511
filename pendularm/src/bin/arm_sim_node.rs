//! The Pendularm live-simulation node: runs the periodic physics/control
//! loop, publishes `/joint_states`, applies `/joint_trajectory` setpoints,
//! and serves every `/arm_sim/*` and `/pid_controller/*` service alongside
//! the transport-free `/arm_sim/integration_step` checkpoint.

use pendularm::json::Json;
use pendularm::nodes::client::NodeClient;
use pendularm::pendularm::arm::Arm;
use pendularm::pendularm::{arm_service, ik_service, integration_service};
use std::io::Write;
use std::net::TcpStream;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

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

fn main() {
    let links = match std::env::var("ARM_SIM_LINKS").as_deref() { Ok("3") => 3, _ => 2 };
    let arm = Arc::new(Mutex::new(Arm::new(links)));

    let client = NodeClient::connect(ADDR, "arm_sim", Duration::from_secs(3), Duration::from_secs(5));
    client.advertise_service("/arm_sim/integration_step", "pendularm/IntegrationStep");
    client.advertise_service("/ik/solve", "pendularm/IkSolve");
    for service in ARM_CONTROL_SERVICES {
        client.advertise_service(service, "pendularm/ArmControl");
    }
    client.advertise_topic("/joint_states", "sensor_msgs/JointState");
    client.subscribe("/joint_trajectory", "trajectory_msgs/JointTrajectory");

    spawn_control_loop(arm.clone(), client.writer());
    run_message_loop(client, arm);
}

/// Ticks the arm and publishes `/joint_states` on its own thread so the
/// physics/publish rate stays steady regardless of how often service calls
/// or trajectory messages arrive on the blocking read loop below.
fn spawn_control_loop(arm: Arc<Mutex<Arm>>, writer: Arc<Mutex<TcpStream>>) {
    thread::spawn(move || {
        let period = Duration::from_secs_f64(1.0 / CONTROL_HZ);
        let mut next_tick = Instant::now();
        loop {
            let message = {
                let mut arm = arm.lock().unwrap();
                arm.advance();
                arm_service::joint_states_message(&arm, wall_clock_stamp())
            };
            let payload = NodeClient::publish_message("/joint_states", &message).to_string();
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

fn wall_clock_stamp() -> (i64, i64) {
    let now = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    (now.as_secs() as i64, now.subsec_nanos() as i64)
}

fn run_message_loop(mut client: NodeClient, arm: Arc<Mutex<Arm>>) {
    while let Some(message) = client.next_message() {
        match message.get("op").and_then(Json::as_str) {
            Some("call_service") => handle_service_call(&client, &arm, &message),
            Some("publish") if message.get("topic").and_then(Json::as_str) == Some("/joint_trajectory") => {
                if let Some(payload) = message.get("msg") {
                    arm_service::apply_joint_trajectory(&mut arm.lock().unwrap(), payload);
                }
            }
            _ => {}
        }
    }
}

fn handle_service_call(client: &NodeClient, arm: &Arc<Mutex<Arm>>, message: &Json) {
    let Some(service) = message.get("service").and_then(Json::as_str) else { return };
    let args = message.get("args").cloned().unwrap_or(Json::Object(vec![]));
    let response = if service == "/arm_sim/integration_step" {
        Some(integration_service::handle(&args))
    } else if service == "/ik/solve" {
        Some(ik_service::handle(&arm.lock().unwrap(), &args))
    } else {
        arm_service::handle(&mut arm.lock().unwrap(), service, &args)
    };
    let Some(response) = response else { return };
    client.service_response(
        service,
        message.get("id").cloned().unwrap_or(Json::Null),
        response.result,
        response.status,
        response.values,
    );
}
