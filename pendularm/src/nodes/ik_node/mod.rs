//! The `ik` node: serves `/ik/solve`, reading the arm's current link lengths
//! from `arm_sim` on every call.

pub mod services;

use crate::nodes::arm_sim_node;
use crate::nodes::client::{Inbound, NodeClient, CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use crate::services::err;

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "ik", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_service("/ik/solve", "pendularm/IkSolve");

    for message in messages {
        let Inbound::Call { service: "/ik/solve", id, args } = Inbound::from(&message) else { continue };
        let outcome = match arm_sim_node::fetch_link_lengths(&client) {
            Ok(lengths) => services::handle(&lengths, &args),
            Err(error) => err(error),
        };
        client.respond("/ik/solve", id, outcome);
    }
}

/// Solves a target through `/ik/solve`. `Err` carries the service's own
/// rejection reason, e.g. that the target is out of reach.
pub fn solve(client: &NodeClient, x: f64, y: f64, phi: Option<f64>) -> Result<Vec<f64>, String> {
    let values = client.call_service("/ik/solve", services::solve_request(x, y, phi), CALL_TIMEOUT)?;
    services::parse_solution(&values).ok_or_else(|| "/ik/solve returned no positions".to_string())
}
