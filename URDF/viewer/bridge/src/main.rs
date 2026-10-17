use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::thread;
use std::time::Duration;
use tungstenite::Message;

const HTTP_ADDR: &str = "127.0.0.1:8089";
const WS_ADDR: &str = "127.0.0.1:8088";
const ROSBRIDGE_ADDR: &str = "127.0.0.1:9095";

const MAX_BODY: usize = 1 << 20;
const BROWSER_QUEUE: usize = 64;
const BROWSER_WRITE_TIMEOUT: Duration = Duration::from_secs(2);

struct Roots {
    web: PathBuf,
    robots: PathBuf,
    choreography: PathBuf,
}

fn main() {
    let roots = roots();
    println!("urdf viewer bridge");
    println!("  open   http://{HTTP_ADDR}/");
    println!("  ws     ws://{WS_ADDR}/ -> rosbridge_server at {ROSBRIDGE_ADDR}");
    println!("  web    {}", roots.web.display());
    println!("  robots {}", roots.robots.display());
    println!("  dances {}", roots.choreography.display());
    thread::spawn(move || serve_http(roots));
    serve_ws();
}

fn roots() -> Roots {
    let from_exe = std::env::current_exe().ok().and_then(|exe| exe.parent()?.parent()?.parent().map(Path::to_path_buf));
    let from_manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let bridge = [from_exe, Some(from_manifest.clone())]
        .into_iter()
        .flatten()
        .find(|bridge| bridge.join("../web/index.html").is_file())
        .unwrap_or(from_manifest);
    Roots { web: bridge.join("../web"), robots: bridge.join("../../robots"), choreography: bridge.join("../choreography") }
}

fn serve_http(roots: Roots) {
    let listener = TcpListener::bind(HTTP_ADDR).expect("failed to bind HTTP port");
    let roots = std::sync::Arc::new(roots);
    for stream in listener.incoming() {
        let Ok(stream) = stream else { continue };
        let roots = roots.clone();
        thread::spawn(move || handle_http(stream, &roots));
    }
}

fn handle_http(mut stream: TcpStream, roots: &Roots) {
    let Ok(clone) = stream.try_clone() else { return };
    let mut reader = BufReader::new(clone);
    let mut request_line = String::new();
    if reader.read_line(&mut request_line).unwrap_or(0) == 0 {
        return;
    }
    let mut content_length = 0;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 || line.trim().is_empty() {
            break;
        }
        if let Some((name, value)) = line.split_once(':') {
            if name.trim().eq_ignore_ascii_case("content-length") {
                content_length = value.trim().parse().unwrap_or(0);
            }
        }
    }

    let mut parts = request_line.split_whitespace();
    let method = parts.next().unwrap_or("");
    let path = parts.next().unwrap_or("/").split('?').next().unwrap_or("/");
    match method {
        "GET" => serve_file(&mut stream, roots, path),
        "POST" => save_choreography(&mut stream, &mut reader, roots, path, content_length),
        _ => respond(&mut stream, 405, "Method Not Allowed", "text/plain", b"method not allowed"),
    }
}

fn serve_file(stream: &mut TcpStream, roots: &Roots, path: &str) {
    let (root, requested) = if let Some(rest) = path.strip_prefix("/robots/") {
        (&roots.robots, rest)
    } else if let Some(rest) = path.strip_prefix("/choreography/") {
        (&roots.choreography, rest)
    } else if path == "/" {
        (&roots.web, "index.html")
    } else {
        (&roots.web, path.trim_start_matches('/'))
    };
    match resolve(root, requested).and_then(|file| fs::read(&file).ok().map(|body| (file, body))) {
        Some((file, body)) => respond(stream, 200, "OK", content_type(&file), &body),
        None => respond(stream, 404, "Not Found", "text/plain", b"not found"),
    }
}

fn choreography_name(path: &str) -> Option<&str> {
    let name = path.strip_prefix("/choreography/")?.strip_suffix(".json")?;
    let valid = (1..=64).contains(&name.len()) && name.bytes().all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'-');
    valid.then_some(name)
}

fn save_choreography(stream: &mut TcpStream, reader: &mut BufReader<TcpStream>, roots: &Roots, path: &str, length: usize) {
    let Some(name) = choreography_name(path) else {
        respond(stream, 404, "Not Found", "text/plain", b"not found");
        return;
    };
    if length == 0 || length > MAX_BODY {
        respond(stream, 413, "Payload Too Large", "text/plain", b"body must be 1 byte to 1 MiB");
        return;
    }
    let mut body = vec![0; length];
    if reader.read_exact(&mut body).is_err() {
        respond(stream, 400, "Bad Request", "text/plain", b"short body");
        return;
    }
    let file = roots.choreography.join(format!("{name}.json"));
    match fs::create_dir_all(&roots.choreography).and_then(|_| fs::write(&file, &body)) {
        Ok(()) => respond(stream, 200, "OK", "application/json", format!("{{\"path\":\"viewer/choreography/{name}.json\"}}").as_bytes()),
        Err(error) => respond(stream, 500, "Internal Server Error", "text/plain", error.to_string().as_bytes()),
    }
}

fn resolve(root: &Path, requested: &str) -> Option<PathBuf> {
    let root = fs::canonicalize(root).ok()?;
    let file = fs::canonicalize(root.join(requested)).ok()?;
    file.starts_with(&root).then_some(file)
}

fn content_type(path: &Path) -> &'static str {
    match path.extension().and_then(|extension| extension.to_str()).map(str::to_ascii_lowercase).as_deref() {
        Some("html") => "text/html; charset=utf-8",
        Some("css") => "text/css; charset=utf-8",
        Some("js") => "text/javascript; charset=utf-8",
        Some("json") => "application/json",
        Some("urdf") | Some("dae") | Some("xml") => "application/xml",
        Some("png") => "image/png",
        Some("jpg") | Some("jpeg") => "image/jpeg",
        Some("stl") => "model/stl",
        Some("mp3") => "audio/mpeg",
        Some("m4a") => "audio/mp4",
        Some("ogg") => "audio/ogg",
        Some("wav") => "audio/wav",
        _ => "application/octet-stream",
    }
}

fn respond(stream: &mut TcpStream, status: u16, reason: &str, content_type: &str, body: &[u8]) {
    let header = format!("HTTP/1.1 {status} {reason}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n", body.len());
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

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

fn bridge_connection(mut ws: tungstenite::WebSocket<TcpStream>) {
    let Ok(browser_write) = ws.get_ref().try_clone() else { return };
    let Ok(broker) = TcpStream::connect(ROSBRIDGE_ADDR) else { return };
    let Ok(mut broker_write) = broker.try_clone() else { return };

    let forward = thread::spawn(move || forward_broker_to_browser(broker, browser_write));
    loop {
        match ws.read() {
            Ok(Message::Text(text)) => {
                if writeln!(broker_write, "{}", text).is_err() {
                    break;
                }
            }
            Ok(Message::Close(_)) | Err(_) => break,
            Ok(_) => {}
        }
    }
    let _ = broker_write.shutdown(Shutdown::Both);
    let _ = forward.join();
}

fn forward_broker_to_browser(broker_read: TcpStream, browser_write: TcpStream) {
    let (queue, lines) = mpsc::sync_channel(BROWSER_QUEUE);
    let shutdown = browser_write.try_clone();
    let writer = thread::spawn(move || write_to_browser(lines, browser_write));
    drain_broker(broker_read, queue);
    let _ = writer.join();
    if let Ok(stream) = shutdown {
        let _ = stream.shutdown(Shutdown::Both);
    }
}

fn drain_broker(broker_read: TcpStream, queue: SyncSender<String>) {
    let mut reader = BufReader::new(broker_read);
    let mut dropped = 0u64;
    loop {
        let mut line = String::new();
        match reader.read_line(&mut line) {
            Ok(0) | Err(_) => return,
            Ok(_) => {}
        }
        match queue.try_send(line.trim_end().to_string()) {
            Ok(()) => {}
            Err(TrySendError::Full(_)) => {
                dropped += 1;
                if dropped % 100 == 1 {
                    println!("  browser is slow; dropped {dropped} messages so far");
                }
            }
            Err(TrySendError::Disconnected(_)) => return,
        }
    }
}

fn write_to_browser(lines: Receiver<String>, mut browser_write: TcpStream) {
    let _ = browser_write.set_write_timeout(Some(BROWSER_WRITE_TIMEOUT));
    for line in lines {
        if write_ws_text_frame(&mut browser_write, &line).is_err() {
            let _ = browser_write.shutdown(Shutdown::Both);
            return;
        }
    }
}

fn write_ws_text_frame(stream: &mut TcpStream, text: &str) -> std::io::Result<()> {
    let payload = text.as_bytes();
    let mut header = vec![0x81u8];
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
