import json
import math


class WireError(ValueError):
    pass


def _reject_constant(name):
    raise WireError("JSON parse error: '{}' is not a JSON value".format(name))


def decode(text):
    try:
        return json.loads(text, parse_constant=_reject_constant)
    except WireError:
        raise
    except (ValueError, RecursionError) as error:
        raise WireError("JSON parse error: {}".format(error)) from None


def _plain(value):
    if value is None or isinstance(value, (bool, str)):
        return value
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            return 0
        if value.is_integer() and abs(value) < 1e16:
            return int(value)
        return value
    if isinstance(value, dict):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    raise TypeError("cannot send {!r} as JSON".format(value))


def encode(value):
    return json.dumps(_plain(value), separators=(",", ":"), ensure_ascii=False, allow_nan=False)


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        return float(value)
    except OverflowError:
        return math.inf if value > 0 else -math.inf


def text(value):
    return value if isinstance(value, str) else None


def array(value):
    return value if isinstance(value, list) else None


def field(message, name):
    return message.get(name) if isinstance(message, dict) else None
