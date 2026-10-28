import socket
import threading
import time

GATEWAY = ("127.0.0.1", 9095)
CONNECT_RETRY_DELAY = 0.01


def tune(sock):
    try:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
        pass
    return sock


class LineWriter:
    def __init__(self, sock):
        self._sock = sock
        self._lock = threading.Lock()

    def send_line(self, line):
        data = line.encode("utf-8", "replace") + b"\n"
        with self._lock:
            try:
                self._sock.sendall(data)
                return True
            except OSError:
                return False

    def shutdown(self):
        try:
            self._sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass


def read_lines(sock):
    reader = sock.makefile("rb")
    try:
        for raw in reader:
            yield raw.rstrip(b"\n").rstrip(b"\r").decode("utf-8")
    except (OSError, UnicodeDecodeError, ValueError):
        return
    finally:
        reader.close()


def connect_with_retry(address):
    while True:
        try:
            return tune(socket.create_connection(address))
        except OSError:
            time.sleep(CONNECT_RETRY_DELAY)


def listen(address):
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind(address)
    listener.listen(128)
    return listener
