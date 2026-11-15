mod requests;
pub mod services;

use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT};
use crate::nodes::description_watcher::spawn_description_watcher;
use services::{LoadedDescription, ROBOT_JACOBIAN, SOLVE_ROBOT, SOLVE_ROBOT_STEP};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const SOLVE_TIMEOUT: Duration = Duration::from_secs(60);

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "inverse_kinematics", HEARTBEAT_TIMEOUT, SOLVE_TIMEOUT);
    client.advertise_service(ROBOT_JACOBIAN, "ik/RobotJacobian");
    client.advertise_service(SOLVE_ROBOT_STEP, "ik/SolveRobotStep");
    client.advertise_service(SOLVE_ROBOT, "ik/SolveRobot");

    let description = Arc::new(Mutex::new(Arc::new(LoadedDescription::default())));
    let watched = description.clone();
    spawn_description_watcher(client.clone(), move |value, version| {
        let loaded = Arc::new(LoadedDescription::parse(value, version));
        *watched.lock().unwrap() = loaded;
    });

    for message in messages {
        let Inbound::Call { service, id, args } = Inbound::from(&message) else { continue };
        let current = description.lock().unwrap().clone();
        if let Some(outcome) = current.handle(service, &args) {
            client.respond(service, id, outcome);
        }
    }
}
