mod requests;
pub mod services;

use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT};
use crate::nodes::description_watcher::spawn_description_watcher;
use services::{LoadedDescription, CHECK_STATE_VALIDITY, PLAN_MOTION};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

const PLAN_TIMEOUT: Duration = Duration::from_secs(60);

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "motion_planner", HEARTBEAT_TIMEOUT, PLAN_TIMEOUT);
    client.advertise_service(PLAN_MOTION, "planning/PlanMotion");
    client.advertise_service(CHECK_STATE_VALIDITY, "planning/CheckStateValidity");

    let description = Arc::new(Mutex::new(Arc::new(LoadedDescription::default())));
    let watched = description.clone();
    spawn_description_watcher(client.clone(), move |value, version| {
        let loaded = Arc::new(LoadedDescription::parse(value, version));
        *watched.lock().unwrap() = loaded;
    });

    for message in messages {
        let Inbound::Call { service, id, args } = Inbound::from(&message) else { continue };
        let service = service.to_string();
        let current = description.lock().unwrap().clone();
        let client = client.clone();
        thread::spawn(move || {
            if let Some(outcome) = current.handle(&service, &args) {
                client.respond(&service, id, outcome);
            }
        });
    }
}
