//! The first Pendularm node: it exposes the standalone integration checkpoint.
//! Live simulation services will join this node as their stateful components land.

use astar_project::nodes::client::NodeClient;
use astar_project::pendularm::integration_service;
use astar_project::json::Json;
use std::time::Duration;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    let mut client = NodeClient::connect(
        ADDR,
        "arm_sim",
        Duration::from_secs(3),
        Duration::from_secs(5),
    );
    client.advertise_service("/arm_sim/integration_step", "pendularm/IntegrationStep");
    while let Some(message) = client.next_message() {
        if message.get("op").and_then(Json::as_str) != Some("call_service") {
            continue;
        }
        let service = match message.get("service").and_then(Json::as_str) {
            Some(service) => service,
            None => continue,
        };
        if service != "/arm_sim/integration_step" {
            continue;
        }
        let args = message.get("args").cloned().unwrap_or(Json::Object(vec![]));
        let response = integration_service::handle(&args);
        client.service_response(
            service,
            message.get("id").cloned().unwrap_or(Json::Null),
            response.result,
            response.status,
            response.values,
        );
    }
}
