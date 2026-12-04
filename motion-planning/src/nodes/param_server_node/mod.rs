pub mod services;

use crate::json::Json;
use crate::nodes::client::{Inbound, NodeClient, CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use services::{get_request, parse_version, ParamStore, GET_PARAM, GET_PARAM_VERSION, SET_PARAM};

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "param_server", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_service(SET_PARAM, "param_server/SetParam");
    client.advertise_service(GET_PARAM, "param_server/GetParam");
    client.advertise_service(GET_PARAM_VERSION, "param_server/GetParamVersion");

    let mut store = ParamStore::default();
    for message in messages {
        let Inbound::Call { service, id, args } = Inbound::from(&message) else { continue };
        if let Some(outcome) = store.handle(service, &args) {
            client.respond(service, id, outcome);
        }
    }
}

pub fn get_param_version(client: &NodeClient, name: &str) -> Result<u64, String> {
    let values = client.call_service(GET_PARAM_VERSION, get_request(name), CALL_TIMEOUT)?;
    parse_version(&values).ok_or_else(|| format!("{} returned no version", GET_PARAM_VERSION))
}

pub fn get_param(client: &NodeClient, name: &str) -> Result<(Json, u64), String> {
    let values = client.call_service(GET_PARAM, get_request(name), CALL_TIMEOUT)?;
    let version = parse_version(&values).ok_or_else(|| format!("{} returned no version", GET_PARAM))?;
    Ok((values.get("value").cloned().unwrap_or(Json::Null), version))
}
