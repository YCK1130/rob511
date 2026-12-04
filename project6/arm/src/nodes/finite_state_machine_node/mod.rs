pub mod services;

use crate::nodes::client::{Inbound, NodeClient, DEMO_HEARTBEAT_TIMEOUT, RECONNECT_DELAY, SERVICE_TIMEOUT};
use services::{FsmNode, FSM_SERVICES, FSM_STATUS, JOINT_STATES, JOINT_TRAJECTORY};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const STATUS_PERIOD: Duration = Duration::from_millis(100);

pub fn run(server_addr: &str) {
    let started = Instant::now();
    let state = Arc::new(Mutex::new(FsmNode::new(PathBuf::from("fsm"))));
    loop {
        serve(server_addr, &state, started);
        println!("finite_state_machine lost its connection; reconnecting");
        thread::sleep(RECONNECT_DELAY);
    }
}

fn serve(server_addr: &str, state: &Arc<Mutex<FsmNode>>, started: Instant) {
    let (client, messages) = NodeClient::connect(server_addr, "finite_state_machine", DEMO_HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_topic(JOINT_TRAJECTORY, "trajectory_msgs/JointTrajectory");
    client.advertise_topic(FSM_STATUS, "fsm/Status");
    client.subscribe(JOINT_STATES, "sensor_msgs/JointState");
    for (service, service_type) in FSM_SERVICES {
        client.advertise_service(service, service_type);
    }

    let alive = Arc::new(AtomicBool::new(true));
    spawn_status_publisher(client.clone(), state.clone(), started, alive.clone());

    for message in messages {
        let now = started.elapsed().as_secs_f64();
        match Inbound::from(&message) {
            Inbound::Publish { topic: JOINT_STATES, msg } => {
                let trajectory = state.lock().unwrap().on_joint_states(msg, now);
                if let Some(trajectory) = trajectory {
                    client.publish(JOINT_TRAJECTORY, &trajectory);
                }
            }
            Inbound::Call { service, id, args } => {
                let outcome = state.lock().unwrap().handle(service, &args, now);
                if let Some(outcome) = outcome {
                    client.respond(service, id, outcome);
                }
            }
            _ => {}
        }
    }
    alive.store(false, Ordering::Relaxed);
}

fn spawn_status_publisher(client: NodeClient, state: Arc<Mutex<FsmNode>>, started: Instant, alive: Arc<AtomicBool>) {
    thread::spawn(move || {
        while alive.load(Ordering::Relaxed) {
            let status = state.lock().unwrap().status(started.elapsed().as_secs_f64());
            client.publish(FSM_STATUS, &status);
            thread::sleep(STATUS_PERIOD);
        }
    });
}
