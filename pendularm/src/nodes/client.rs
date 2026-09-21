use crate::json::{self, Json};
use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

pub struct NodeClient {
    reader: BufReader<TcpStream>,
    writer: Arc<Mutex<TcpStream>>,
    node_id: String,
    heartbeat_stop: Arc<AtomicBool>,
}

impl NodeClient {
    pub fn connect(
        server_addr: &str,
        node_id: &str,
        heartbeat_timeout: Duration,
        service_timeout: Duration,
    ) -> Self {
        let stream = connect_with_retry(server_addr);
        let reader = BufReader::new(stream.try_clone().expect("clone node connection"));
        let writer = Arc::new(Mutex::new(stream.try_clone().expect("clone node writer")));
        let heartbeat_stop = Arc::new(AtomicBool::new(false));
        let client = NodeClient {
            reader,
            writer,
            node_id: node_id.to_string(),
            heartbeat_stop: heartbeat_stop.clone(),
        };
        client.send(Json::obj(vec![
            ("op", Json::String("register_node".into())),
            ("node_id", Json::String(node_id.into())),
            (
                "heartbeat_timeout_ms",
                Json::Number(heartbeat_timeout.as_millis() as f64),
            ),
            (
                "service_timeout_ms",
                Json::Number(service_timeout.as_millis() as f64),
            ),
        ]));

        let writer = client.writer.clone();
        let node_id = client.node_id.clone();
        thread::spawn(move || {
            let millis = ((heartbeat_timeout.as_millis() * 2) / 3).max(1) as u64;
            let interval = Duration::from_millis(millis);
            while !heartbeat_stop.load(Ordering::Relaxed) {
                thread::sleep(interval);
                if heartbeat_stop.load(Ordering::Relaxed) {
                    break;
                }
                let message = Json::obj(vec![
                    ("op", Json::String("heartbeat".into())),
                    ("node_id", Json::String(node_id.clone())),
                ]);
                let mut stream = match writer.lock() {
                    Ok(stream) => stream,
                    Err(poisoned) => poisoned.into_inner(),
                };
                if writeln!(stream, "{}", message).is_err() || stream.flush().is_err() {
                    break;
                }
            }
        });
        client
    }

    pub fn send(&self, message: Json) {
        let line = message.to_string();
        let mut stream = match self.writer.lock() {
            Ok(stream) => stream,
            Err(poisoned) => poisoned.into_inner(),
        };
        let _ = writeln!(stream, "{}", line);
        let _ = stream.flush();
    }

    pub fn next_message(&mut self) -> Option<Json> {
        let mut line = String::new();
        match self.reader.read_line(&mut line) {
            Ok(0) | Err(_) => None,
            Ok(_) => json::parse(line.trim_end()).ok(),
        }
    }

    pub fn advertise_service(&self, service: &str, service_type: &str) {
        self.send(Json::obj(vec![
            ("op", Json::String("advertise_service".into())),
            ("service", Json::String(service.into())),
            ("type", Json::String(service_type.into())),
        ]));
    }

    pub fn advertise_topic(&self, topic: &str, topic_type: &str) {
        self.send(Json::obj(vec![
            ("op", Json::String("advertise".into())),
            ("topic", Json::String(topic.into())),
            ("type", Json::String(topic_type.into())),
        ]));
    }

    pub fn subscribe(&self, topic: &str, topic_type: &str) {
        self.send(Json::obj(vec![
            ("op", Json::String("subscribe".into())),
            ("topic", Json::String(topic.into())),
            ("type", Json::String(topic_type.into())),
        ]));
    }

    pub fn publish(&self, topic: &str, message: &Json) {
        self.send(Self::publish_message(topic, message));
    }

    pub fn publish_message(topic: &str, message: &Json) -> Json {
        Json::obj(vec![
            ("op", Json::String("publish".into())),
            ("topic", Json::String(topic.into())),
            ("msg", message.clone()),
        ])
    }

    pub fn service_response_message(
        service: &str,
        id: Json,
        result: bool,
        status: String,
        values: Json,
    ) -> Json {
        Json::obj(vec![
            ("op", Json::String("service_response".into())),
            ("service", Json::String(service.into())),
            ("id", id),
            ("values", values),
            ("result", Json::Bool(result)),
            ("status", Json::String(status)),
        ])
    }

    pub fn service_response(
        &self,
        service: &str,
        id: Json,
        result: bool,
        status: String,
        values: Json,
    ) {
        self.send(Self::service_response_message(
            service, id, result, status, values,
        ));
    }

    pub fn writer(&self) -> Arc<Mutex<TcpStream>> {
        self.writer.clone()
    }
}

impl Drop for NodeClient {
    fn drop(&mut self) {
        self.heartbeat_stop.store(true, Ordering::Relaxed);
        let message = Json::obj(vec![
            ("op", Json::String("shutdown_node".into())),
            ("node_id", Json::String(self.node_id.clone())),
        ]);
        if let Ok(mut stream) = self.writer.lock() {
            let _ = writeln!(stream, "{}", message);
            let _ = stream.flush();
        }
    }
}

fn connect_with_retry(server_addr: &str) -> TcpStream {
    loop {
        match TcpStream::connect(server_addr) {
            Ok(stream) => return stream,
            Err(_) => thread::sleep(Duration::from_millis(10)),
        }
    }
}
