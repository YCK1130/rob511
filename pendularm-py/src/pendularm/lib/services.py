import math
from dataclasses import dataclass, field
from typing import List, Tuple

from pendularm.lib import wire
from pendularm.lib.errors import Rejected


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
