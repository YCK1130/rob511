import math
import struct
from dataclasses import dataclass, field
from typing import List, Tuple

from motion_planning.lib import wire
from motion_planning.lib.errors import Rejected


@dataclass
class ServiceResult:
    result: bool
    status: str
    values: object
    publishes: List[Tuple[str, object]] = field(default_factory=list)

    def publishing(self, topic, message):
        self.publishes.append((topic, message))
        return self


def ok(values):
    return ServiceResult(True, "", values)


def err(status):
    return rejected(status, {})


def rejected(status, values):
    return ServiceResult(False, str(status), values)


def has_field(args, name):
    return isinstance(args, dict) and name in args


def number(args, name):
    value = wire.number(wire.field(args, name))
    if value is None or not math.isfinite(value):
        raise Rejected("'{}' must be a finite number".format(name))
    return value


def optional_number(args, name):
    if not has_field(args, name):
        return None
    return number(args, name)


def parse_numbers(value):
    items = wire.array(value)
    if items is None:
        return None
    numbers = [wire.number(item) for item in items]
    return None if None in numbers else numbers


def number_list(value, length, what):
    numbers = parse_numbers(value)
    if numbers is None or len(numbers) != length or not all(math.isfinite(number) for number in numbers):
        raise Rejected("{} must be a list of exactly {} numbers".format(what, length))
    return numbers


def iteration_limit(args, default):
    if not has_field(args, "max_iterations"):
        return default
    count = wire.number(args["max_iterations"])
    if count is None or not math.isfinite(count) or count < 1.0:
        raise Rejected("'max_iterations' must be an integer of at least 1")
    return int(math.floor(count))


def positive_number(args, name, default):
    value = optional_number(args, name)
    if value is None:
        return default
    if value <= 0.0:
        raise Rejected("'{}' must be positive".format(name))
    return value


def seed(args, default):
    value = wire.number(wire.field(args, "seed"))
    if value is None or not math.isfinite(value):
        return default
    return struct.unpack("<Q", struct.pack("<d", value))[0]


def is_object(value):
    return isinstance(value, dict)
