mod common;

use common::{start_broker, values, wait_for_services, Client};
use std::thread;
use std::time::Duration;
use urdf_fk::json::Json;
use urdf_fk::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use urdf_fk::services::ok;

const BIG: usize = 1_200_000;

fn big_text() -> String {
    "<link name=\"a&amp;b\"/>\n\t\u{1F916}".repeat(BIG / 30)
}

#[test]
fn publish_carries_lines_over_one_mebibyte() {
    let addr = start_broker();
    let mut listener = Client::connect(addr);
    listener.subscribe("/big");
    let mut talker = Client::connect(addr);
    talker.advertise("/big");
    thread::sleep(Duration::from_millis(100));
    let text = big_text();
    talker.publish("/big", Json::obj(vec![("data", Json::String(text.clone()))]));
    listener.listen(Duration::from_millis(500));
    let received = listener.take("/big");
    assert_eq!(received.len(), 1);
    assert_eq!(received[0].get("data").and_then(Json::as_str), Some(text.as_str()));
}

#[test]
fn forwarded_service_round_trips_lines_over_one_mebibyte() {
    let addr = start_broker();
    let server = addr.to_string();
    thread::spawn(move || {
        let (client, messages) = NodeClient::connect(&server, "echo", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
        client.advertise_service("/echo", "x");
        for message in messages {
            if let Inbound::Call { service: "/echo", id, args } = Inbound::from(&message) {
                client.respond("/echo", id, ok(args));
            }
        }
    });
    wait_for_services(addr, &["/echo"]);
    let text = big_text();
    let mut caller = Client::connect(addr);
    let response = caller.call("/echo", Json::obj(vec![("value", Json::String(text.clone()))]));
    assert_eq!(values(&response).get("value").and_then(Json::as_str), Some(text.as_str()));
}
