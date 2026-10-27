import json
import math
import sys
from pathlib import Path

SOURCE = Path(__file__).resolve().parent.parent / "src"
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))


def args(text):
    return json.loads(text)


def close(a, b, tolerance=1e-9):
    return abs(a - b) <= tolerance


def all_close(actual, expected, tolerance=1e-9):
    return len(actual) == len(expected) and all(close(a, b, tolerance) for a, b in zip(actual, expected))


def run_ticks(arm, seconds):
    for _ in range(round(seconds * 60.0)):
        arm.run_for(1.0 / 60.0)


def uneven_params(links):
    from pendularm.arm import Parameters
    params = Parameters(links)
    params.masses = [1.3, 0.8, 0.5][:links]
    params.lengths = [1.1, 0.7, 0.4][:links]
    return params


def potential_energy(params, q):
    from pendularm.arm import absolute_angles
    phi = absolute_angles(q)
    base_y = 0.0
    total = 0.0
    for index, angle in enumerate(phi):
        com_y = base_y + 0.5 * params.lengths[index] * math.sin(angle)
        base_y += params.lengths[index] * math.sin(angle)
        total += params.masses[index] * params.gravity * com_y
    return total


def total_energy(params, q, qdot):
    from pendularm.arm import mass_matrix
    m = mass_matrix(params, q)
    kinetic = sum(0.5 * qdot[i] * m[i][j] * qdot[j] for i in range(len(q)) for j in range(len(q)))
    return kinetic + potential_energy(params, q)


def poses(links):
    return [[math.sin((k * 7 + j * 3) * 0.61) * 2.5 for j in range(links)] for k in range(12)]


def runtime_links(ros):
    reply = ros.call_service("/arm_sim/set_params", {})
    assert reply["result"] is True, reply
    return len(reply["values"]["lengths"])


def take(ros, topic):
    taken = [message for message in ros.pending if message.get("op") == "publish" and message.get("topic") == topic]
    ros.pending[:] = [message for message in ros.pending if message not in taken]
    return [message["msg"] for message in taken]


def latest(ros, topic, settle=0.1):
    drain(ros, settle)
    messages = take(ros, topic)
    assert messages, "nothing published on {}".format(topic)
    ros.pending.clear()
    return messages[-1]


def drain(ros, seconds):
    try:
        ros.wait_for(lambda message: False, seconds)
    except TimeoutError:
        pass
