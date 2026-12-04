pub mod services;

use crate::json::Json;
use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use crate::nodes::description_watcher::spawn_description_watcher;
use crate::nodes::param_server_node::set_param;
use services::{parse_description, RobotState, DESCRIPTION_STATUS};
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

const TF_PERIOD: Duration = Duration::from_millis(100);

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "robot_state_publisher", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_topic("/tf", "tf/tfMessage");
    client.subscribe("/joint_states", "sensor_msgs/JointState");

    let state = Arc::new(Mutex::new(RobotState::default()));
    let watched = state.clone();
    spawn_description_watcher(client.clone(), Arc::new(AtomicBool::new(true)), move |client, value, version| process_description(client, &watched, value, version));
    spawn_tf_publisher(client.clone(), state.clone());

    for message in messages {
        if let Inbound::Publish { topic: "/joint_states", msg } = Inbound::from(&message) {
            state.lock().unwrap().apply_joint_states(msg);
        }
    }
}

fn publish_tf(client: &NodeClient, state: &RobotState) {
    if let Some(message) = state.tf_message() {
        client.publish("/tf", &message);
    }
}

fn spawn_tf_publisher(client: NodeClient, state: Arc<Mutex<RobotState>>) {
    thread::spawn(move || loop {
        publish_tf(&client, &state.lock().unwrap());
        thread::sleep(TF_PERIOD);
    });
}

fn process_description(client: &NodeClient, state: &Mutex<RobotState>, value: &Json, version: u64) {
    let outcome = parse_description(value);
    let status = {
        let mut state = state.lock().unwrap();
        let outcome = outcome.map(|robot| {
            state.load(version, robot);
            publish_tf(client, &state);
        });
        state.status(version, outcome)
    };
    let _ = set_param(client, DESCRIPTION_STATUS, status.to_json());
}
