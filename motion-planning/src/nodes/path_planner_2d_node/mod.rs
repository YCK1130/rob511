mod requests;
pub mod services;

use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT};
use services::{plan_path_2d, PLAN_PATH_2D};
use std::thread;
use std::time::Duration;

const PLAN_TIMEOUT: Duration = Duration::from_secs(60);

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "path_planner_2d", HEARTBEAT_TIMEOUT, PLAN_TIMEOUT);
    client.advertise_service(PLAN_PATH_2D, "planning/PlanPath2D");
    for message in messages {
        let Inbound::Call { service, id, args } = Inbound::from(&message) else { continue };
        if service != PLAN_PATH_2D {
            continue;
        }
        let client = client.clone();
        thread::spawn(move || client.respond(PLAN_PATH_2D, id, plan_path_2d(&args)));
    }
}
