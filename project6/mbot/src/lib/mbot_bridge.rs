use crate::json::{self, Json};
use crate::mbot_msgs::{request_message, response_data};
use crate::websocket::{Endpoint, WebSocket};
use std::time::Duration;

pub const BRIDGE_TIMEOUT: Duration = Duration::from_secs(3);

pub trait MbotLink {
    fn request(&self, channel: (&str, &str)) -> Result<Json, String>;
    fn publish(&self, message: &Json) -> Result<(), String>;
}

pub struct BridgeLink {
    pub endpoint: Endpoint,
}

impl MbotLink for BridgeLink {
    fn request(&self, channel: (&str, &str)) -> Result<Json, String> {
        let mut socket = WebSocket::connect(&self.endpoint, BRIDGE_TIMEOUT)?;
        socket.send_text(&request_message(channel).to_string())?;
        let reply = socket.read_text();
        socket.close();
        let reply = json::parse(&reply?).map_err(|error| format!("MBot Bridge sent invalid JSON: {error}"))?;
        response_data(&reply, channel)
    }

    fn publish(&self, message: &Json) -> Result<(), String> {
        let socket = WebSocket::connect(&self.endpoint, BRIDGE_TIMEOUT)?;
        let sent = socket.send_text(&message.to_string());
        socket.close();
        sent
    }
}
