from dataclasses import dataclass
from typing import Optional

from pendularm.lib.services import optional_number
from pendularm.nodes.ik_action_node.services import target_message

START = "/ik_trial/start"
SKIP = "/ik_trial/skip"
STOP = "/ik_trial/stop"
STATUS = "/ik_trial/status"


@dataclass
class StartRequest:
    duration: Optional[float]
    epsilon: Optional[float]
    success_hold: Optional[float]


def parse_start(args):
    return StartRequest(
        optional_number(args, "duration"),
        optional_number(args, "epsilon"),
        optional_number(args, "success_hold"),
    )


def status_message(trial):
    status = trial.status()
    return {
        "running": status.running,
        "elapsed": status.elapsed,
        "duration": status.duration,
        "targets_reached": status.targets_reached,
        "target": None if status.target is None else target_message(status.target),
        "error": status.error,
        "desired_positions": None if status.desired_positions is None else list(status.desired_positions),
        "action_status": status.action_status,
    }
