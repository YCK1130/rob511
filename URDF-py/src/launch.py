import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

SOURCE = Path(__file__).resolve().parent
GATEWAY = ("127.0.0.1", 9095)
STARTUP_TIMEOUT = 5.0
POLL_PERIOD = 0.1
STOP_GRACE = 2.0


def start(component):
    return component, subprocess.Popen([sys.executable, str(SOURCE / "{}.py".format(component))])


def gateway_ready(process):
    deadline = time.monotonic() + STARTUP_TIMEOUT
    while time.monotonic() < deadline:
        if process.poll() is not None:
            return False
        try:
            socket.create_connection(GATEWAY, timeout=0.2).close()
            return True
        except OSError:
            time.sleep(0.05)
    return False


def stop(running):
    for _, process in running:
        if process.poll() is None:
            process.terminate()
    for _, process in running:
        try:
            process.wait(timeout=STOP_GRACE)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def supervise(running):
    while True:
        for component, process in running:
            status = process.poll()
            if status is not None:
                print("launch: {} exited with status {}".format(component, status), file=sys.stderr, flush=True)
                return status or 1
        time.sleep(POLL_PERIOD)


def main(components):
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    gateway, nodes = components[0], components[1:]
    running = [start(gateway)]
    try:
        if not gateway_ready(running[0][1]):
            print("launch: {} is not listening on {}:{}".format(gateway, *GATEWAY), file=sys.stderr, flush=True)
            return 1
        running.extend(start(node) for node in nodes)
        return supervise(running)
    except KeyboardInterrupt:
        return 130
    finally:
        stop(running)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
