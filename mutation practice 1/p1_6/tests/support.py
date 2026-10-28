import os
import sys
from pathlib import Path

SOURCE = Path(__file__).resolve().parent.parent / "src"
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))

from astar_project.grid import OccupancyGrid


def unique(name):
    return "/{}_{}".format(name, os.getpid())


def pose(x, y):
    return {
        "header": {"frame_id": "map"},
        "pose": {
            "position": {"x": x, "y": y, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
    }


def plan_request(start, goal, tolerance=0.0):
    return {"start": pose(*start), "goal": pose(*goal), "tolerance": tolerance}


def map_message(resolution, width, height, origin_x, origin_y, data):
    return {
        "header": {"frame_id": "map"},
        "info": {
            "resolution": resolution,
            "width": width,
            "height": height,
            "origin": {
                "position": {"x": origin_x, "y": origin_y, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            },
        },
        "data": list(data),
    }


CORRIDOR = [
    ".....",
    "..#..",
    ".....",
    "..#..",
    ".....",
]


def rows_to_data(rows):
    return [100 if cell == "#" else 0 for row in rows for cell in row]


def corridor_map():
    return map_message(1.0, 5, 5, 0.0, 0.0, rows_to_data(CORRIDOR))


def grid_from_rows(rows, resolution=1.0, origin=(0.0, 0.0)):
    grid = OccupancyGrid.from_message(
        map_message(resolution, len(rows[0]), len(rows), origin[0], origin[1], rows_to_data(rows)))
    assert grid is not None, rows
    return grid


def publish_map(ros, message):
    ros.advertise("/map", "nav_msgs/OccupancyGrid")
    ros.publish("/map", message)
    barrier = ros.call_service("/heapify", {"values": []})
    assert barrier["result"] is True, barrier


def poses_xy(plan):
    return [(entry["pose"]["position"]["x"], entry["pose"]["position"]["y"]) for entry in plan["poses"]]


def nothing_arrives(ros, match, timeout=0.3):
    try:
        message = ros.wait_for(match, timeout)
    except TimeoutError:
        return True
    raise AssertionError("unexpected message: {}".format(message))


def xorshift32(seed):
    state = seed & 0xFFFFFFFF
    while True:
        state ^= (state << 13) & 0xFFFFFFFF
        state ^= state >> 17
        state ^= (state << 5) & 0xFFFFFFFF
        yield state
