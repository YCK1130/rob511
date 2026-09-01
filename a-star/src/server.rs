use crate::broker::{send_line, Broker};
use crate::grid::OccupancyGrid;
use crate::json::{self, Json};
use crate::services;
use std::io::{BufRead, BufReader};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;

/// Runs the accept loop on an already-bound listener, dispatching each
/// connection to its own thread. Blocks forever (or until the listener
/// errors out). Bind the listener yourself so callers can pick a fixed
/// port in production or an OS-assigned ephemeral port (`127.0.0.1:0`) in
/// tests.
pub fn serve(listener: TcpListener, broker: Arc<Broker>) {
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
                            let session_id = msg.get("id").and_then(|v| v.as_str());
                            broker.set_map(grid, session_id);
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

                // Only clone the map (and only briefly lock the broker to do
                // so) when the service actually needs it, so heap calls and
                // other connections' pub/sub traffic are never blocked by a
                // slow /plan_path search. A call whose `id` matches a
                // private session (see broker::get_map) gets that session's
                // own map, immune to any other client's concurrent publish.
                let session_id = call_id.as_str();
                let map = if service == "/plan_path" || service == "/plan_path_explore" {
                    broker.get_map(session_id)
                } else {
                    None
                };
                let outcome = services::dispatch(&service, args, map.as_ref());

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
