use crate::broker::{send_line, Broker};
use crate::json::{self, Json};
use std::io::{BufRead, BufReader};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

/// How long ordinary forwarded calls wait before giving up.
const FORWARDED_CALL_TIMEOUT: Duration = Duration::from_millis(800);

/// Runs the accept loop on an already-bound listener, dispatching each
/// connection to its own thread. Blocks forever (or until the listener
/// errors out). Bind the listener yourself so callers can pick a fixed
/// port in production or an OS-assigned ephemeral port (`127.0.0.1:0`) in
/// tests.
pub fn serve(listener: TcpListener, broker: Arc<Broker>) {
    broker.start_heartbeat_monitor();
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
            "register_node" => {
                let node_id = msg.get("node_id").and_then(|v| v.as_str()).unwrap_or("");
                let timeout_ms = msg
                    .get("heartbeat_timeout_ms")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                let service_timeout_ms = msg
                    .get("service_timeout_ms")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(5000.0);
                let result = if timeout_ms > 0.0 {
                    broker.register_node(
                        id,
                        node_id,
                        Duration::from_millis(timeout_ms as u64),
                        Duration::from_millis(service_timeout_ms as u64),
                        writer.clone(),
                    )
                } else {
                    Err("heartbeat_timeout_ms must be positive".into())
                };
                match result {
                    Ok(()) => send_status(
                        &writer,
                        "info",
                        &format!("registered node {}", node_id),
                        msg.get("id"),
                    ),
                    Err(error) => send_status(&writer, "error", &error, msg.get("id")),
                }
            }
            "heartbeat" => {
                let node_id = msg.get("node_id").and_then(|v| v.as_str()).unwrap_or("");
                if !broker.heartbeat(id, node_id) {
                    send_status(&writer, "error", "invalid node heartbeat", msg.get("id"));
                }
            }
            "shutdown_node" => {
                let node_id = msg.get("node_id").and_then(|v| v.as_str()).unwrap_or("");
                if broker.heartbeat(id, node_id) {
                    broker.disconnect_client(id, "node_shutdown");
                }
                return;
            }
            "advertise" => {
                if let Some(topic) = msg.get("topic").and_then(|v| v.as_str()) {
                    broker.advertise_topic(topic, id);
                }
            }
            "unadvertise" => {
                if let Some(topic) = msg.get("topic").and_then(|v| v.as_str()) {
                    broker.unadvertise_topic(topic, id);
                }
            }
            "advertise_service" => {
                if let Some(service) = msg.get("service").and_then(|v| v.as_str()) {
                    broker.advertise_service(service, id, writer.clone());
                    send_status(
                        &writer,
                        "info",
                        &format!("advertising service {}", service),
                        msg.get("id"),
                    );
                }
            }
            "unadvertise_service" => {
                if let Some(service) = msg.get("service").and_then(|v| v.as_str()) {
                    broker.unadvertise_service(service, id);
                }
            }
            "service_response" => {
                // A reply to a call_service WE forwarded on a provider's
                // behalf: its `id` is the correlation id we minted for that
                // forward, not the original caller's own id. Only valid
                // from the specific connection that call was forwarded to.
                if let Some(correlation_id) = msg
                    .get("id")
                    .and_then(|v| v.as_str())
                    .and_then(|s| s.parse::<u64>().ok())
                {
                    broker.touch_node(id);
                    broker.deliver_service_response(correlation_id, id, msg.clone());
                }
            }
            "subscribe" => {
                if let Some(topic) = msg.get("topic").and_then(|v| v.as_str()) {
                    broker.subscribe(topic, id, writer.clone());
                    send_status(
                        &writer,
                        "info",
                        &format!("subscribed to {}", topic),
                        msg.get("id"),
                    );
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
                    if !broker.is_advertised(topic, id) {
                        send_status(
                            &writer,
                            "error",
                            &format!(
                                "cannot publish to '{}': this connection has not advertised it",
                                topic
                            ),
                            msg.get("id"),
                        );
                    } else {
                        broker.publish(topic, payload);
                    }
                }
            }
            "call_service" => {
                let service = msg
                    .get("service")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let call_id = msg.get("id").cloned().unwrap_or(Json::Null);
                let args = msg.get("args").cloned().unwrap_or(Json::Object(vec![]));

                if let Some((provider_id, provider_writer, provider_timeout)) =
                    broker.find_provider(&service)
                {
                    let broker = broker.clone();
                    let caller_writer = writer.clone();
                    thread::spawn(move || {
                        forward_service_call(
                            broker,
                            caller_writer,
                            service,
                            call_id,
                            args,
                            provider_id,
                            provider_writer,
                            provider_timeout.unwrap_or(FORWARDED_CALL_TIMEOUT),
                        );
                    });
                } else {
                    let response = Json::obj(vec![
                        ("op", Json::String("service_response".into())),
                        ("service", Json::String(service.clone())),
                        ("id", call_id),
                        ("values", Json::Object(vec![])),
                        ("result", Json::Bool(false)),
                        (
                            "status",
                            Json::String(format!("unknown service '{}'", service)),
                        ),
                    ]);
                    send_line(&writer, &response.to_string());
                }
            }
            other => {
                send_status(
                    &writer,
                    "error",
                    &format!("unknown op '{}'", other),
                    msg.get("id"),
                );
            }
        }
    }

    broker.unsubscribe_all(id);
}

fn forward_service_call(
    broker: Arc<Broker>,
    caller_writer: Arc<Mutex<TcpStream>>,
    service: String,
    call_id: Json,
    args: Json,
    provider_id: u64,
    provider_writer: Arc<Mutex<TcpStream>>,
    timeout: Duration,
) {
    let (tx, rx) = mpsc::channel::<Json>();
    let correlation_id = broker.begin_pending_call(provider_id, tx);
    let forwarded = Json::obj(vec![
        ("op", Json::String("call_service".into())),
        ("service", Json::String(service.clone())),
        ("id", Json::String(correlation_id.to_string())),
        ("args", args),
    ]);
    send_line(&provider_writer, &forwarded.to_string());

    let provider_msg = match rx.recv_timeout(timeout) {
        Ok(message) => message,
        Err(_) => {
            broker.cancel_pending_call(correlation_id);
            Json::obj(vec![
                ("values", Json::Object(vec![])),
                ("result", Json::Bool(false)),
                ("status", Json::String("service call timed out".into())),
            ])
        }
    };
    let response = Json::obj(vec![
        ("op", Json::String("service_response".into())),
        ("service", Json::String(service)),
        ("id", call_id),
        (
            "values",
            provider_msg
                .get("values")
                .cloned()
                .unwrap_or(Json::Object(vec![])),
        ),
        (
            "result",
            provider_msg
                .get("result")
                .cloned()
                .unwrap_or(Json::Bool(false)),
        ),
        (
            "status",
            provider_msg
                .get("status")
                .cloned()
                .unwrap_or(Json::String(String::new())),
        ),
    ]);
    send_line(&caller_writer, &response.to_string());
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
