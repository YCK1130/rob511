import math

from astar_project.lib import wire

FREE_BELOW = 50
INDEX_LIMIT = 2 ** 63 - 1
INDEX_FLOOR = -2 ** 63


class OccupancyGrid:
    def __init__(self, resolution, width, height, origin_x, origin_y, data):
        self.resolution = resolution
        self.width = width
        self.height = height
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = data
        self._free_flags = None

    def __repr__(self):
        return "OccupancyGrid({}x{}, resolution={}, origin=({}, {}))".format(
            self.width, self.height, self.resolution, self.origin_x, self.origin_y)

    @classmethod
    def from_message(cls, message):
        info = wire.field(message, "info")
        position = wire.field(wire.field(info, "origin"), "position")
        resolution = wire.number(wire.field(info, "resolution"))
        width = wire.number(wire.field(info, "width"))
        height = wire.number(wire.field(info, "height"))
        origin_x = wire.number(wire.field(position, "x"))
        origin_y = wire.number(wire.field(position, "y"))
        cells = wire.array(wire.field(message, "data"))
        if None in (resolution, width, height, origin_x, origin_y) or cells is None:
            return None
        width = _truncate(width)
        height = _truncate(height)
        if len(cells) != width * height:
            return None
        data = [_truncate(wire.number(value) or 0.0) for value in cells]
        return cls(resolution, width, height, origin_x, origin_y, data)

    def in_bounds(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height

    def is_free(self, x, y):
        if not self.in_bounds(x, y):
            return False
        return 0 <= self.data[y * self.width + x] < FREE_BELOW

    def free_flags(self):
        if self._free_flags is None:
            self._free_flags = bytes(1 if 0 <= value < FREE_BELOW else 0 for value in self.data)
        return self._free_flags

    def all_free(self):
        return all(0 <= value < FREE_BELOW for value in self.data)

    def world_to_cell(self, world_x, world_y):
        return (
            _cell_index(world_x - self.origin_x, self.resolution),
            _cell_index(world_y - self.origin_y, self.resolution),
        )

    def cell_to_world(self, cell_x, cell_y):
        return (
            self.origin_x + (cell_x + 0.5) * self.resolution,
            self.origin_y + (cell_y + 0.5) * self.resolution,
        )


def _divide(numerator, denominator):
    if denominator == 0:
        if numerator == 0 or numerator != numerator:
            return math.nan
        return math.copysign(math.inf, numerator) * math.copysign(1.0, denominator)
    return numerator / denominator


def _cell_index(offset, resolution):
    cells = _divide(offset, resolution)
    if math.isfinite(cells):
        return _truncate(math.floor(cells))
    return _truncate(cells)


def _truncate(value):
    if value != value:
        return 0
    if value >= INDEX_LIMIT:
        return INDEX_LIMIT
    if value <= INDEX_FLOOR:
        return INDEX_FLOOR
    return int(value)
