from dataclasses import dataclass

from motion_planning.lib import wire
from motion_planning.lib.errors import Rejected
from motion_planning.lib.services import is_object, iteration_limit, number, number_list, positive_number, seed
from motion_planning.plane import Circle, Rectangle, World
from motion_planning.random import DEFAULT_SEED

DEFAULT_STEP_SIZE = 0.25
DEFAULT_MAX_ITERATIONS = 5000


@dataclass
class PathRequest:
    world: World
    start: tuple
    goal: tuple
    step_size: float
    max_iterations: int
    seed: int


def path_request(args):
    if not is_object(args):
        raise Rejected("args must be an object")
    start = point(args.get("start"), "'start'")
    goal = point(args.get("goal"), "'goal'")
    world = World(boundary(args.get("boundary")), obstacles(args.get("obstacles")))
    return PathRequest(world, start, goal, positive_number(args, "step_size", DEFAULT_STEP_SIZE),
                       iteration_limit(args, DEFAULT_MAX_ITERATIONS), seed(args, DEFAULT_SEED))


def point(value, what):
    x, y = number_list(value, 2, what)
    return (x, y)


def boundary(value):
    if not is_object(value):
        raise Rejected("'boundary' must be an object with 'min' and 'max'")
    return Rectangle(point(value.get("min"), "'boundary.min'"), point(value.get("max"), "'boundary.max'"))


def obstacles(value):
    entries = wire.array(value)
    if entries is None:
        raise Rejected("'obstacles' must be a list")
    circles = []
    for index, entry in enumerate(entries):
        what = "obstacles[{}]".format(index)
        if not is_object(entry):
            raise Rejected("{} must be an object".format(what))
        center = point(entry.get("center"), "{}.center".format(what))
        try:
            radius = number(entry, "radius")
        except Rejected as error:
            raise Rejected("{}: {}".format(what, error)) from None
        circles.append(Circle(center, radius))
    return circles
