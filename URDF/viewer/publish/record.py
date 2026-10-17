import json
import re
import socket
import sys
import threading
import time

ADDR = ("127.0.0.1", 9095)
EPSILON = 0.05
LOOPS = 2
SETTLE = 2.0


def slug(text):
    return re.sub(r"[^a-z0-9]+", "_", text.strip().lower()).strip("_")[:40] or "pose"


def fsm_document(cues):
    names = [f"k{index + 1}_{slug(cue['name'])}" for index, cue in enumerate(cues)]
    states = []
    for name, cue in zip(names, cues):
        joints = sorted(cue["positions"])
        states.append({
            "name": name,
            "target": {"joint_names": joints, "positions": [cue["positions"][joint] for joint in joints]},
            "epsilon": EPSILON,
            "transitions": [{"name": f"to_{other}", "next_state": other} for other in names],
        })
    return {"initial_state": names[0], "states": states}, names


class Client:
    def __init__(self):
        self.socket = socket.create_connection(ADDR)
        self.reader = self.socket.makefile("r")
        self.lock = threading.Lock()
        self.responses = {}
        self.frames = []
        self.recording_since = None
        self.next_id = 0
        threading.Thread(target=self.read, daemon=True).start()
        self.send({"op": "subscribe", "topic": "/xform_world", "type": "x"})

    def send(self, message):
        with self.lock:
            self.socket.sendall((json.dumps(message) + "\n").encode())

    def read(self):
        for line in self.reader:
            message = json.loads(line)
            if message.get("op") == "service_response":
                self.responses[message.get("id")] = message
            elif message.get("op") == "publish" and message.get("topic") == "/xform_world" and self.recording_since is not None:
                self.frames.append((time.monotonic() - self.recording_since, message["msg"]["transforms"]))

    def call(self, service, args):
        self.next_id += 1
        call_id = f"record:{self.next_id}"
        self.send({"op": "call_service", "service": service, "id": call_id, "args": args})
        deadline = time.monotonic() + 5
        while call_id not in self.responses:
            if time.monotonic() > deadline:
                raise RuntimeError(f"{service} did not respond; is make demo running?")
            time.sleep(0.005)
        response = self.responses.pop(call_id)
        if not response.get("result"):
            raise RuntimeError(f"{service}: {response.get('status')}")
        return response.get("values", {})


def pose_of(matrix):
    m = matrix
    trace = m[0] + m[5] + m[10]
    if trace > 0:
        s = (trace + 1.0) ** 0.5 * 2
        w, x, y, z = 0.25 * s, (m[6] - m[9]) / s, (m[8] - m[2]) / s, (m[1] - m[4]) / s
    elif m[0] > m[5] and m[0] > m[10]:
        s = (1.0 + m[0] - m[5] - m[10]) ** 0.5 * 2
        w, x, y, z = (m[6] - m[9]) / s, 0.25 * s, (m[4] + m[1]) / s, (m[8] + m[2]) / s
    elif m[5] > m[10]:
        s = (1.0 + m[5] - m[0] - m[10]) ** 0.5 * 2
        w, x, y, z = (m[8] - m[2]) / s, (m[4] + m[1]) / s, 0.25 * s, (m[9] + m[6]) / s
    else:
        s = (1.0 + m[10] - m[0] - m[5]) ** 0.5 * 2
        w, x, y, z = (m[1] - m[4]) / s, (m[8] + m[2]) / s, (m[9] + m[6]) / s, 0.25 * s
    return [round(value, 5) for value in (m[12], m[13], m[14], x, y, z, w)]


def main():
    urdf_path, choreography_path, duration, out_path = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
    cues = sorted(json.load(open(choreography_path))["cues"], key=lambda cue: cue["t"])
    document, names = fsm_document(cues)
    client = Client()
    client.call("/param_server/set_param", {"name": "robot_description", "value": open(urdf_path).read()})
    time.sleep(1.0)
    client.call("/fsm/update_logic", document)
    time.sleep(SETTLE)

    start = time.monotonic()
    fired = names[0]
    while True:
        elapsed = time.monotonic() - start
        if elapsed >= LOOPS * duration:
            break
        song_time = elapsed % duration
        if elapsed >= (LOOPS - 1) * duration and client.recording_since is None:
            client.recording_since = start + (LOOPS - 1) * duration
        current = names[0]
        for name, cue in zip(names, cues):
            if cue["t"] <= song_time:
                current = name
        if current != fired:
            client.call("/fsm/fire_transition", {"transition": f"to_{current}"})
            fired = current
        time.sleep(0.005)

    frames = [(t, transforms) for t, transforms in client.frames if 0 <= t < duration]
    links = [entry["child_frame_id"] for entry in frames[0][1]]
    rows = []
    for t, transforms in frames:
        by_link = {entry["child_frame_id"]: entry["matrix"] for entry in transforms}
        if all(link in by_link for link in links):
            rows.append([round(t, 4)] + [value for link in links for value in pose_of(by_link[link])])
    json.dump({"duration": duration, "links": links, "frames": rows}, open(out_path, "w"), separators=(",", ":"))
    print(f"recorded {len(rows)} frames of {len(links)} links over {duration:.2f} s into {out_path}")


main()
