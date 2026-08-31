use astar_project::broker::{send_line, Broker};
use astar_project::grid::OccupancyGrid;
use astar_project::json::{self, Json};
use astar_project::services;
use std::io::{BufRead, BufReader};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    let listener = TcpListener::bind(ADDR).expect("failed to bind 127.0.0.1:9095");
    println!("rosbridge_server listening on {}", ADDR);

    let broker = Arc::new(Broker::new());
    let next_id = AtomicU64::new(1);

    for stream in listener.incoming() {
        let stream = match stream {
            Ok(s) => s,
            Err(_) => continue,
        };
        let id = next_id.fetch_add(1, Ordering::SeqCst);
        let broker = broker.clone();
        thread::spawn(move || handle_client(id, stream, broker));
    }
}

fn handle_client(id: u64, stream: TcpStream, broker: Arc<Broker>) {
    let writer = match stream.try_clone() {
        Ok(s) => Arc::new(Mutex::new(s)),
        Err(_) => return,
    };
    let reader = BufReader::new(stream);

    for line in reader.lines() {
        let line = match line {
            Ok(l) => l,
            Err(_) => break,
        };
        if line.trim().is_empty() {
            continue;
        }

        let msg = match json::parse(&line) {
            Ok(j) => j,
            Err(e) => {
                send_status(&writer, "error", &e.to_string(), None);
                continue;
            }
        };

        let op = msg.get("op").and_then(|v| v.as_str()).unwrap_or("");
        match op {
            "advertise" | "advertise_service" | "unadvertise" | "unadvertise_service" => {
                // Accepted implicitly: built-in services/topics are always available.
            }
            "subscribe" => {
                if let Some(topic) = msg.get("topic").and_then(|v| v.as_str()) {
                    broker.subscribe(topic, id, writer.clone());
                    send_status(&writer, "info", &format!("subscribed to {}", topic), msg.get("id"));
                }
            }
            "unsubscribe" => {
                if let Some(topic) = msg.get("topic").and_then(|v| v.as_str()) {
                    broker.unsubscribe(topic, id);
                }
            }
            "publish" => {
                if let (Some(topic), Some(payload)) =
                    (msg.get("topic").and_then(|v| v.as_str()), msg.get("msg"))
                {
                    if topic == "/map" {
                        if let Some(grid) = OccupancyGrid::from_json(payload) {
                            broker.set_map(grid);
                        } else {
                            send_status(&writer, "error", "malformed /map message", msg.get("id"));
                        }
                    }
                    broker.publish(topic, payload);
                }
            }
            "call_service" => {
                let service = msg.get("service").and_then(|v| v.as_str()).unwrap_or("").to_string();
                let call_id = msg.get("id").cloned().unwrap_or(Json::Null);
                let empty_args = Json::Object(vec![]);
                let args = msg.get("args").unwrap_or(&empty_args);

                let outcome = broker.with_map(|map| services::dispatch(&service, args, map));

                if let Some((topic, payload)) = &outcome.publish {
                    broker.publish(topic, payload);
                }

                let response = Json::obj(vec![
                    ("op", Json::String("service_response".into())),
                    ("service", Json::String(service)),
                    ("id", call_id),
                    ("values", outcome.values),
                    ("result", Json::Bool(outcome.result)),
                    ("status", Json::String(outcome.status)),
                ]);
                send_line(&writer, &response.to_string());
            }
            other => {
                send_status(&writer, "error", &format!("unknown op '{}'", other), msg.get("id"));
            }
        }
    }

    broker.unsubscribe_all(id);
}

fn send_status(writer: &Arc<Mutex<TcpStream>>, level: &str, message: &str, id: Option<&Json>) {
    let status_id = id.cloned().unwrap_or(Json::Null);
    let response = Json::obj(vec![
        ("op", Json::String("status".into())),
        ("level", Json::String(level.into())),
        ("msg", Json::String(message.into())),
        ("id", status_id),
    ]);
    send_line(writer, &response.to_string());
}
