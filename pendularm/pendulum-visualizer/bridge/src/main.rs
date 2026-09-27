//! WebSocket <-> TCP bridge for the pendulum-visualizer web UI.
//!
//! Browsers can't dial a raw TCP socket, but the pendularm rosbridge
//! protocol only speaks TCP/JSON-lines (see `pendularm::nodes::client`).
//! This binary re-exposes that exact same protocol over WebSocket: every WS
//! text message a browser sends is forwarded, verbatim, as one line to
//! `rosbridge_server`, and every line read back is forwarded, verbatim, as
//! one WS text message. The browser-side `rosbridge-client.js` speaks the
//! identical op-based protocol (`register_node`, `subscribe`,
//! `call_service`, `publish`, ...) as the Rust `NodeClient`.
//!
//! Also serves the static `web/` files over plain HTTP on a second port,
//! so opening one URL loads the whole tool.
//!
//! Not part of the pendularm Project 2 submission -- this is a standalone
//! dev/demo tool that happens to talk to the same rosbridge_server.

use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::thread;
use tungstenite::Message;

const HTTP_ADDR: &str = "127.0.0.1:8099";
const WS_ADDR: &str = "127.0.0.1:8098";
const ROSBRIDGE_ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("pendulum-visualizer bridge");
    println!("  open  http://{HTTP_ADDR}/");
    println!("  ws    ws://{WS_ADDR}/  (bridges to rosbridge_server at {ROSBRIDGE_ADDR})");
    println!("  make sure rosbridge_server + arm_sim_node are running (pendularm's `make run`)");

    let web_root = web_root();
    println!("  web   {}", web_root.display());
    thread::spawn(move || serve_http(web_root));
    serve_ws();
}

/// Finds `web/` at runtime rather than trusting the compile-time crate path
/// alone, so the tool keeps working after its folder is moved: next to the
/// executable (`bridge/target/<profile>/`), then the crate path it was
/// built from, then the current directory.
fn web_root() -> PathBuf {
    let from_exe = std::env::current_exe().ok().and_then(|exe| exe.parent()?.parent()?.parent().map(|bridge| bridge.join("..").join("web")));
    let from_manifest = Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("web");
    let candidates = [from_exe, Some(from_manifest), Some(PathBuf::from("web")), Some(PathBuf::from("../web"))];
    candidates
        .iter()
        .flatten()
        .find(|path| path.join("index.html").is_file())
        .cloned()
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("web"))
}

// --- Static file server -----------------------------------------------

fn serve_http(root: PathBuf) {
    let listener = TcpListener::bind(HTTP_ADDR).expect("failed to bind HTTP port");
    for stream in listener.incoming() {
        let Ok(stream) = stream else { continue };
        let root = root.clone();
        thread::spawn(move || handle_http(stream, &root));
    }
}

fn handle_http(mut stream: TcpStream, root: &Path) {
    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });
    let mut request_line = String::new();
    if reader.read_line(&mut request_line).unwrap_or(0) == 0 {
        return;
    }
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 || line.trim().is_empty() {
            break;
        }
    }

    let mut parts = request_line.split_whitespace();
    let method = parts.next().unwrap_or("");
    let path = parts.next().unwrap_or("/");
    if method != "GET" {
        respond(&mut stream, 405, "Method Not Allowed", "text/plain", b"method not allowed");
        return;
    }

    let requested = if path == "/" { "index.html" } else { path.trim_start_matches('/') };
    let Ok(root_canonical) = fs::canonicalize(root) else {
        let message = format!("web root {} not found", root.display());
        respond(&mut stream, 500, "Internal Server Error", "text/plain", message.as_bytes());
        return;
    };
    let file_path = root_canonical.join(requested);
    let Ok(file_canonical) = fs::canonicalize(&file_path) else {
        respond(&mut stream, 404, "Not Found", "text/plain", b"not found");
        return;
    };
    if !file_canonical.starts_with(&root_canonical) {
        respond(&mut stream, 403, "Forbidden", "text/plain", b"forbidden");
        return;
    }
    match fs::read(&file_canonical) {
        Ok(body) => respond(&mut stream, 200, "OK", content_type(&file_canonical), &body),
        Err(_) => respond(&mut stream, 404, "Not Found", "text/plain", b"not found"),
    }
}

fn content_type(path: &Path) -> &'static str {
    match path.extension().and_then(|e| e.to_str()) {
        Some("html") => "text/html; charset=utf-8",
        Some("css") => "text/css; charset=utf-8",
        Some("js") => "text/javascript; charset=utf-8",
        Some("json") => "application/json",
        _ => "application/octet-stream",
    }
}

fn respond(stream: &mut TcpStream, status: u16, reason: &str, content_type: &str, body: &[u8]) {
    let header = format!("HTTP/1.1 {status} {reason}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", body.len());
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

// --- WebSocket <-> TCP bridge -------------------------------------------

fn serve_ws() {
    let listener = TcpListener::bind(WS_ADDR).expect("failed to bind WS port");
    for stream in listener.incoming() {
        let Ok(stream) = stream else { continue };
        thread::spawn(move || {
            if let Ok(ws) = tungstenite::accept(stream) {
                bridge_connection(ws);
            }
        });
    }
}

/// Pumps messages bidirectionally between one browser WebSocket and one
/// fresh TCP connection to `rosbridge_server`.
///
/// Deliberately does *not* share tungstenite's `WebSocket` object between
/// threads: a blocking `.read()` on it would hold any lock protecting it
/// for the entire wait, starving a concurrent `.send()`. Instead, the
/// browser-facing raw socket is cloned once via `try_clone` (a plain TCP
/// full-duplex handle, safe to read on one thread and write on another,
/// same pattern this repo's `NodeClient`/broker already use), and the
/// TCP-to-browser direction writes minimal, unmasked WS text frames
/// directly onto that clone -- bypassing tungstenite for that side
/// entirely, so each direction only ever touches its own object.
fn bridge_connection(mut ws: tungstenite::WebSocket<TcpStream>) {
    let Ok(browser_write) = ws.get_ref().try_clone() else { return };
    let Ok(broker) = TcpStream::connect(ROSBRIDGE_ADDR) else { return };
    let Ok(broker_write) = broker.try_clone() else { return };

    let forward_handle = thread::spawn(move || forward_broker_to_browser(broker, browser_write));

    let mut broker_write = broker_write;
    loop {
        match ws.read() {
            Ok(Message::Text(text)) => {
                if writeln!(broker_write, "{}", text).is_err() {
                    break;
                }
            }
            Ok(Message::Close(_)) | Err(_) => break,
            Ok(_) => {} // ignore ping/pong/binary frames
        }
    }
    let _ = broker_write.shutdown(Shutdown::Both);
    let _ = forward_handle.join();
}

fn forward_broker_to_browser(broker_read: TcpStream, mut browser_write: TcpStream) {
    let mut reader = BufReader::new(broker_read);
    loop {
        let mut line = String::new();
        match reader.read_line(&mut line) {
            Ok(0) | Err(_) => break,
            Ok(_) => {
                if write_ws_text_frame(&mut browser_write, line.trim_end()).is_err() {
                    break;
                }
            }
        }
    }
    let _ = browser_write.shutdown(Shutdown::Both);
}

/// Writes one unmasked WebSocket text frame (RFC 6455 §5.2) -- a server
/// never masks its frames, only a client does, so this needs none of
/// tungstenite's masking logic.
fn write_ws_text_frame(stream: &mut TcpStream, text: &str) -> std::io::Result<()> {
    let payload = text.as_bytes();
    let mut header = vec![0x81u8]; // FIN=1, opcode=1 (text)
    match payload.len() {
        len if len <= 125 => header.push(len as u8),
        len if len <= u16::MAX as usize => {
            header.push(126);
            header.extend_from_slice(&(len as u16).to_be_bytes());
        }
        len => {
            header.push(127);
            header.extend_from_slice(&(len as u64).to_be_bytes());
        }
    }
    stream.write_all(&header)?;
    stream.write_all(payload)?;
    stream.flush()
}
