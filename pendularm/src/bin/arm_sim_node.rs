//! The first Pendularm node: it exposes the standalone integration checkpoint.
//! Live simulation services will join this node as their stateful components land.

use pendularm::nodes::client::NodeClient;
use pendularm::pendularm::integration_service;
use pendularm::pendularm::{arm::Arm, arm_service};
use pendularm::json::Json;
use std::time::Duration;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    let links = match std::env::var("ARM_SIM_LINKS").as_deref() { Ok("3") => 3, _ => 2 };
    let mut arm = Arm::new(links);
    let mut client = NodeClient::connect(
        ADDR,
        "arm_sim",
        Duration::from_secs(3),
        Duration::from_secs(5),
    );
    client.advertise_service("/arm_sim/integration_step", "pendularm/IntegrationStep");
    for service in ["/arm_sim/set_params", "/arm_sim/set_integrator", "/arm_sim/pause", "/arm_sim/reset", "/pid_controller/enable"] {
        client.advertise_service(service, "pendularm/ArmControl");
    }
    while let Some(message) = client.next_message() {
        if message.get("op").and_then(Json::as_str) != Some("call_service") {
            continue;
        }
        let service = match message.get("service").and_then(Json::as_str) {
            Some(service) => service,
            None => continue,
        };
        let args = message.get("args").cloned().unwrap_or(Json::Object(vec![]));
        let response = if service == "/arm_sim/integration_step" { integration_service::handle(&args) }
            else if let Some(response) = arm_service::handle(&mut arm, service, &args) { response }
            else { continue };
        client.service_response(
            service,
            message.get("id").cloned().unwrap_or(Json::Null),
            response.result,
            response.status,
            response.values,
        );
    }
}
