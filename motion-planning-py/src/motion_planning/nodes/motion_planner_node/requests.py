import math

from motion_planning.collision import Scene, Sphere
from motion_planning.configuration_space import BASE_NAMES
from motion_planning.lib import wire
from motion_planning.lib.errors import Rejected
from motion_planning.lib.services import is_object, number, number_list
from motion_planning.plane import Rectangle
from motion_planning.transform import Vec3


def scene(value):
    if not is_object(value):
        raise Rejected("'scene' must be an object")
    boundary = value.get("boundary")
    if not is_object(boundary):
        raise Rejected("'scene.boundary' must be an object")
    low = number_list(boundary.get("min"), 3, "'scene.boundary.min'")
    high = number_list(boundary.get("max"), 3, "'scene.boundary.max'")
    entries = wire.array(value.get("spheres"))
    if entries is None:
        raise Rejected("'scene.spheres' must be a list")
    spheres = []
    for index, entry in enumerate(entries):
        what = "'scene.spheres[{}]'".format(index)
        if not is_object(entry):
            raise Rejected("{} must be an object".format(what))
        center = number_list(entry.get("center"), 3, "{} center".format(what))
        try:
            radius = number(entry, "radius")
        except Rejected as error:
            raise Rejected("{}: {}".format(what, error)) from None
        spheres.append(Sphere(Vec3(*center), radius))
    return Scene(Rectangle((low[0], low[1]), (high[0], high[1])), spheres)


def names_base(value):
    names = wire.array(wire.field(value, "name"))
    return names is not None and any(isinstance(name, str) and name in BASE_NAMES for name in names)


def configuration(space, value, what):
    malformed = "{} must be an object with 'name' and 'position' lists".format(what)
    if not is_object(value):
        raise Rejected(malformed)
    names = wire.array(value.get("name"))
    positions = wire.array(value.get("position"))
    if names is None or positions is None:
        raise Rejected(malformed)
    if len(names) != len(positions):
        raise Rejected("{} has {} names but {} positions".format(what, len(names), len(positions)))
    index_of = {coordinate.name: index for index, coordinate in enumerate(space.coordinates)}
    state = [0.0] * len(space.coordinates)
    for name, position in zip(names, positions):
        if not isinstance(name, str) or name not in index_of:
            continue
        number_value = wire.number(position)
        if number_value is None or not math.isfinite(number_value):
            raise Rejected("{}: position of '{}' is not a number".format(what, name))
        state[index_of[name]] = number_value
    return state
