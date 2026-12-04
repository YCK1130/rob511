pub mod services;

use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use services::WorldState;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

const XFORM_WORLD_PERIOD: Duration = Duration::from_millis(100);

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "robot_world_state_publisher", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_topic("/xform_world", "xform_world/MatrixTransformArray");
    client.subscribe("/tf", "tf/tfMessage");
    client.subscribe("/global_pose", "geometry_msgs/Pose");

    let state = Arc::new(Mutex::new(WorldState::default()));
    spawn_xform_world_publisher(client.clone(), state.clone());

    for message in messages {
        match Inbound::from(&message) {
            Inbound::Publish { topic: "/tf", msg } => state.lock().unwrap().apply_tf(msg),
            Inbound::Publish { topic: "/global_pose", msg } => state.lock().unwrap().apply_global_pose(msg),
            _ => {}
        }
    }
}

fn spawn_xform_world_publisher(client: NodeClient, state: Arc<Mutex<WorldState>>) {
    thread::spawn(move || loop {
        let message = state.lock().unwrap().xform_world_message();
        if let Some(message) = message {
            client.publish("/xform_world", &message);
        }
        thread::sleep(XFORM_WORLD_PERIOD);
    });
}
