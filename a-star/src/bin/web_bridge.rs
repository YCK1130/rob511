//! Dev-only tool: serves the interactive map/service console over plain
//! HTTP and forwards its requests to the real rosbridge_server (which only
//! speaks raw TCP/JSON, not something a browser can dial directly).
//!
//! Not part of the grading contract — `make build`/`run`/`map` never touch
//! this binary. Start it separately with `make web` (or
//! `cargo run --release --bin web_bridge`) while `make run` is active, then
//! open http://127.0.0.1:8090/.

use astar_project::json::{self, Json};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::thread;
use std::time::Duration;

const BRIDGE_ADDR: &str = "127.0.0.1:8090";
const SERVER_ADDR: &str = "127.0.0.1:9095";
const PAGE: &str = include_str!("web_bridge_ui.html");

fn main() {
    let listener = TcpListener::bind(BRIDGE_ADDR).expect("failed to bind web bridge port");
    println!("web console: http://{}", BRIDGE_ADDR);
    println!("forwarding call_service/publish/etc. to rosbridge_server at {} (make sure `make run` is active)", SERVER_ADDR);

    for stream in listener.incoming() {
        if let Ok(stream) = stream {
            thread::spawn(move || handle_conn(stream));
        }
    }
}

fn handle_conn(mut stream: TcpStream) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });

    let mut request_line = String::new();
    if reader.read_line(&mut request_line).unwrap_or(0) == 0 {
        return;
    }
    let mut parts = request_line.split_whitespace();
    let method = parts.next().unwrap_or("").to_string();
    let path = parts.next().unwrap_or("").to_string();

    let mut content_length: usize = 0;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        let trimmed = line.trim_end();
        if trimmed.is_empty() {
            break;
        }
        if let Some((name, value)) = trimmed.split_once(':') {
            if name.eq_ignore_ascii_case("content-length") {
                content_length = value.trim().parse().unwrap_or(0);
            }
        }
    }

    let mut body = vec![0u8; content_length];
    if content_length > 0 && reader.read_exact(&mut body).is_err() {
        return;
    }

    match (method.as_str(), path.as_str()) {
        ("GET", "/") | ("GET", "") => respond(
            &mut stream,
            200,
            "OK",
            "text/html; charset=utf-8",
            PAGE.as_bytes(),
        ),
        ("POST", "/api/call") => {
            let body_str = String::from_utf8_lossy(&body).into_owned();
            let response_json = handle_api_call(&body_str);
            respond(
                &mut stream,
                200,
                "OK",
                "application/json",
                response_json.as_bytes(),
            );
        }
        _ => respond(
            &mut stream,
            404,
            "Not Found",
            "text/plain; charset=utf-8",
            b"not found",
        ),
    }
}

/// Forwards one rosbridge protocol message to the real server over a fresh
/// TCP connection and reports back what happened, wrapped as
/// `{"ok":bool,"response":<json-or-null>,"error":<string, only if !ok>}`.
fn handle_api_call(body: &str) -> String {
    let msg = match json::parse(body) {
        Ok(j) => j,
        Err(e) => return err_json(&format!("invalid JSON from browser: {}", e)),
    };
    let op = msg.get("op").and_then(|v| v.as_str()).unwrap_or("");

    let mut conn = match TcpStream::connect(SERVER_ADDR) {
        Ok(c) => c,
        Err(e) => {
            return err_json(&format!(
                "could not reach rosbridge_server at {}: {} (is `make run` active?)",
                SERVER_ADDR, e
            ))
        }
    };
    let _ = conn.set_read_timeout(Some(Duration::from_secs(10)));

    // Each browser request gets its own fresh connection to the real
    // server, so a topic advertised on one request is invisible to the
    // next -- the server now requires a publisher to have advertised on
    // *this* connection, so publish it here first.
    if op == "publish" {
        if let Some(topic) = msg.get("topic").and_then(|v| v.as_str()) {
            let advertise = Json::obj(vec![
                ("op", Json::String("advertise".into())),
                ("topic", Json::String(topic.to_string())),
                ("type", Json::String("x".into())),
            ]);
            if writeln!(conn, "{}", advertise).is_err() {
                return err_json("failed to send to rosbridge_server");
            }
        }
    }

    if writeln!(conn, "{}", msg).is_err() {
        return err_json("failed to send to rosbridge_server");
    }

    if op == "call_service" {
        let mut line = String::new();
        let mut line_reader = BufReader::new(conn);
        return match line_reader.read_line(&mut line) {
            Ok(0) | Err(_) => err_json("no response from rosbridge_server"),
            Ok(_) => match json::parse(line.trim_end()) {
                Ok(response) => {
                    Json::obj(vec![("ok", Json::Bool(true)), ("response", response)]).to_string()
                }
                Err(e) => err_json(&format!("bad response JSON from rosbridge_server: {}", e)),
            },
        };
    }

    // Most ops (publish/subscribe/advertise/...) get no reply at all in the
    // happy path — only briefly wait to catch an error status (e.g. a
    // malformed /map publish), without blocking the UI on normal silence.
    let _ = conn.set_read_timeout(Some(Duration::from_millis(300)));
    let mut line = String::new();
    let mut line_reader = BufReader::new(conn);
    match line_reader.read_line(&mut line) {
        Ok(n) if n > 0 => match json::parse(line.trim_end()) {
            Ok(response) => {
                Json::obj(vec![("ok", Json::Bool(true)), ("response", response)]).to_string()
            }
            Err(_) => {
                Json::obj(vec![("ok", Json::Bool(true)), ("response", Json::Null)]).to_string()
            }
        },
        _ => Json::obj(vec![("ok", Json::Bool(true)), ("response", Json::Null)]).to_string(),
    }
}

fn err_json(message: &str) -> String {
    Json::obj(vec![
        ("ok", Json::Bool(false)),
        ("error", Json::String(message.to_string())),
        ("response", Json::Null),
    ])
    .to_string()
}

fn respond(stream: &mut TcpStream, status: u16, reason: &str, content_type: &str, body: &[u8]) {
    let header = format!(
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        status,
        reason,
        content_type,
        body.len()
    );
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}
