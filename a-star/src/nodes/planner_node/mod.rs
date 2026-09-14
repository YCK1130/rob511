use crate::grid::OccupancyGrid;
use crate::json::Json;
use crate::nodes::client::NodeClient;
use crate::services;
use std::io::Write;
use std::sync::{Arc, Mutex};
use std::thread;

const MAP_TOPIC: &str = "/map";
const PATH_TOPIC: &str = "/path";
const PLANNER_SERVICES: [&str; 2] = ["/plan_path", "/plan_path_explore"];

pub fn run(server_addr: &str) {
    let mut client = NodeClient::connect(
        server_addr,
        "planner_node",
        std::time::Duration::from_secs(1),
        std::time::Duration::from_secs(10),
    );
    client.subscribe(MAP_TOPIC, "nav_msgs/OccupancyGrid");
    client.advertise_topic(PATH_TOPIC, "x");
    for service in PLANNER_SERVICES {
        client.advertise_service(service, "nav_msgs/GetPlan");
    }

    let map = Arc::new(Mutex::new(None::<OccupancyGrid>));
    loop {
        let message = match client.next_message() {
            Some(message) => message,
            None => return,
        };
        match message.get("op").and_then(|value| value.as_str()) {
            Some("publish")
                if message.get("topic").and_then(|value| value.as_str()) == Some(MAP_TOPIC) =>
            {
                if let Some(payload) = message.get("msg") {
                    *map.lock().unwrap() = OccupancyGrid::from_json(payload);
                }
            }
            Some("call_service") => {
                let service = message
                    .get("service")
                    .and_then(|value| value.as_str())
                    .unwrap_or("");
                if !PLANNER_SERVICES.contains(&service) {
                    continue;
                }
                let service = service.to_string();
                let args = message.get("args").cloned().unwrap_or(Json::Object(vec![]));
                let call_id = message.get("id").cloned().unwrap_or(Json::Null);
                let map = map.lock().unwrap().clone();
                let writer = client.writer();
                thread::spawn(move || {
                    let outcome = services::dispatch(&service, &args, map.as_ref());
                    let publish_line = outcome.publish.as_ref().map(|(topic, payload)| {
                        NodeClient::publish_message(topic, payload).to_string()
                    });
                    let response = NodeClient::service_response_message(
                        &service,
                        call_id,
                        outcome.result,
                        outcome.status,
                        outcome.values,
                    );
                    let response_line = response.to_string();
                    let mut stream = match writer.lock() {
                        Ok(stream) => stream,
                        Err(poisoned) => poisoned.into_inner(),
                    };
                    if let Some(line) = publish_line {
                        if writeln!(stream, "{}", line).is_err() {
                            return;
                        }
                    }
                    if writeln!(stream, "{}", response_line).is_err() {
                        return;
                    }
                    let _ = stream.flush();
                });
            }
            _ => {}
        }
    }
}
