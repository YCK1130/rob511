import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from astar_project.lib import wire
from astar_project.lib.transport import GATEWAY

BRIDGE_ADDRESS = ("127.0.0.1", 8090)
PAGE = (Path(__file__).resolve().parent / "web_bridge_ui.html").read_bytes()
CALL_TIMEOUT = 10.0
QUIET_TIMEOUT = 0.3


def error_reply(text):
    return {"ok": False, "error": text, "response": None}


def read_reply(sock, timeout):
    sock.settimeout(timeout)
    buffer = b""
    try:
        while b"\n" not in buffer:
            chunk = sock.recv(65536)
            if not chunk:
                return None
            buffer += chunk
    except OSError:
        return None
    return buffer.split(b"\n", 1)[0].decode("utf-8", "replace")


def forward(body):
    try:
        message = wire.decode(body)
    except wire.WireError as error:
        return error_reply("invalid JSON from browser: {}".format(error))
    op = wire.text(wire.field(message, "op")) or ""
    try:
        sock = socket.create_connection(GATEWAY, timeout=CALL_TIMEOUT)
    except OSError as error:
        return error_reply("could not reach rosbridge_server at {}:{}: {} (is `make run` active?)".format(
            GATEWAY[0], GATEWAY[1], error))
    with sock:
        lines = []
        topic = wire.text(wire.field(message, "topic"))
        if op == "publish" and topic is not None:
            lines.append({"op": "advertise", "topic": topic, "type": "x"})
        lines.append(message)
        try:
            sock.sendall(b"".join(wire.encode(line).encode("utf-8") + b"\n" for line in lines))
        except OSError:
            return error_reply("failed to send to rosbridge_server")
        reply = read_reply(sock, CALL_TIMEOUT if op == "call_service" else QUIET_TIMEOUT)
    if reply is None:
        if op == "call_service":
            return error_reply("no response from rosbridge_server")
        return {"ok": True, "response": None}
    try:
        return {"ok": True, "response": wire.decode(reply)}
    except wire.WireError as error:
        if op == "call_service":
            return error_reply("bad response JSON from rosbridge_server: {}".format(error))
        return {"ok": True, "response": None}


class ConsoleHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", ""):
            self.respond(200, "text/html; charset=utf-8", PAGE)
        else:
            self.respond(404, "text/plain; charset=utf-8", b"not found")

    def do_POST(self):
        if self.path != "/api/call":
            self.respond(404, "text/plain; charset=utf-8", b"not found")
            return
        length = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(length).decode("utf-8", "replace")
        self.respond(200, "application/json", wire.encode(forward(body)).encode("utf-8"))

    def respond(self, status, content_type, body):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)


def main():
    server = ThreadingHTTPServer(BRIDGE_ADDRESS, ConsoleHandler)
    print("web console: http://{}:{}".format(*BRIDGE_ADDRESS), flush=True)
    print("forwarding to rosbridge_server at {}:{} (make sure `make run` is active)".format(*GATEWAY), flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
