import math
from collections import namedtuple

from pendularm.lib import wire
from pendularm.lib.errors import Rejected

INTEGRATORS = ("euler", "midpoint", "verlet", "rk4")

State = namedtuple("State", "position velocity")


def parse_integrator(name):
    return name if name in INTEGRATORS else None


def step(method, time, state, dt, acceleration):
    positions, velocities = step_n(
        method, time, [state.position], [state.velocity], dt,
        lambda t, q, qdot: [acceleration(t, q[0], qdot[0])])
    return State(positions[0], velocities[0])


def _combine(positions, velocities, velocity_scale, accelerations, acceleration_scale):
    return (
        [q + v * velocity_scale for q, v in zip(positions, velocities)],
        [v + a * acceleration_scale for v, a in zip(velocities, accelerations)],
    )


def step_n(method, time, positions, velocities, dt, acceleration):
    if method == "euler":
        a = acceleration(time, positions, velocities)
        return _combine(positions, velocities, dt, a, dt)
    if method == "midpoint":
        a0 = acceleration(time, positions, velocities)
        mid_q, mid_v = _combine(positions, velocities, dt * 0.5, a0, dt * 0.5)
        a_mid = acceleration(time + dt * 0.5, mid_q, mid_v)
        return (
            [q + v * dt for q, v in zip(positions, mid_v)],
            [v + a * dt for v, a in zip(velocities, a_mid)],
        )
    if method == "verlet":
        a0 = acceleration(time, positions, velocities)
        predicted_q = [q + v * dt + 0.5 * a * dt * dt for q, v, a in zip(positions, velocities, a0)]
        predicted_v = [v + a * dt for v, a in zip(velocities, a0)]
        a1 = acceleration(time + dt, predicted_q, predicted_v)
        return (
            predicted_q,
            [v + 0.5 * (first + second) * dt for v, first, second in zip(velocities, a0, a1)],
        )
    if method == "rk4":
        a1 = acceleration(time, positions, velocities)
        q2, v2 = _combine(positions, velocities, dt * 0.5, a1, dt * 0.5)
        a2 = acceleration(time + dt * 0.5, q2, v2)
        q3, v3 = _combine(positions, velocities, dt * 0.5, a2, dt * 0.5)
        a3 = acceleration(time + dt * 0.5, q3, v3)
        q4, v4 = _combine(positions, velocities, dt, a3, dt)
        a4 = acceleration(time + dt, q4, v4)
        return (
            [q + dt * (v + 2.0 * v2[i] + 2.0 * v3[i] + v4[i]) / 6.0 for i, (q, v) in enumerate(zip(positions, velocities))],
            [v + dt * (a1[i] + 2.0 * a2[i] + 2.0 * a3[i] + a4[i]) / 6.0 for i, v in enumerate(velocities)],
        )
    raise ValueError("unknown integrator {!r}".format(method))


def _divide(a, b):
    if b == 0:
        if a == 0 or a != a:
            return math.nan
        return math.copysign(math.inf, a) * math.copysign(1.0, b)
    return a / b


def _odd_integer(value):
    return math.isfinite(value) and value == int(value) and int(value) % 2 == 1


def _power(base, exponent):
    try:
        return math.pow(base, exponent)
    except OverflowError:
        return -math.inf if base < 0 and _odd_integer(exponent) else math.inf
    except ValueError:
        if base == 0 and exponent < 0:
            return math.copysign(math.inf, base) if _odd_integer(exponent) else math.inf
        return math.nan


def _guarded(function):
    def evaluate(value):
        try:
            return function(value)
        except ValueError:
            return math.nan
        except OverflowError:
            return math.inf
    return evaluate


def _natural_log(value):
    if value == 0:
        return -math.inf
    return math.log(value)


BINARY = {
    "+": lambda a, b: a + b,
    "-": lambda a, b: a - b,
    "*": lambda a, b: a * b,
    "/": _divide,
    "^": _power,
}

FUNCTIONS = {
    "sin": _guarded(math.sin),
    "cos": _guarded(math.cos),
    "tan": _guarded(math.tan),
    "exp": _guarded(math.exp),
    "sqrt": _guarded(math.sqrt),
    "ln": _guarded(_natural_log),
    "abs": abs,
}


class Number:
    def __init__(self, value):
        self.value = value

    def evaluate(self, time):
        return self.value

    def compile(self):
        value = self.value
        return lambda time: value

    def __repr__(self):
        return repr(self.value)


class Time:
    def evaluate(self, time):
        return time

    def compile(self):
        return lambda time: time

    def __repr__(self):
        return "t"


class Negate:
    def __init__(self, operand):
        self.operand = operand

    def evaluate(self, time):
        return -self.operand.evaluate(time)

    def compile(self):
        operand = self.operand.compile()
        return lambda time: -operand(time)

    def __repr__(self):
        return "(-{!r})".format(self.operand)


class Binary:
    def __init__(self, op, left, right):
        self.op = op
        self.left = left
        self.right = right

    def evaluate(self, time):
        return BINARY[self.op](self.left.evaluate(time), self.right.evaluate(time))

    def compile(self):
        left = self.left.compile()
        right = self.right.compile()
        if self.op == "+":
            return lambda time: left(time) + right(time)
        if self.op == "-":
            return lambda time: left(time) - right(time)
        if self.op == "*":
            return lambda time: left(time) * right(time)
        operation = BINARY[self.op]
        return lambda time: operation(left(time), right(time))

    def __repr__(self):
        return "({!r} {} {!r})".format(self.left, self.op, self.right)


class Call:
    def __init__(self, name, argument):
        self.name = name
        self.argument = argument

    def evaluate(self, time):
        return FUNCTIONS[self.name](self.argument.evaluate(time))

    def compile(self):
        function = FUNCTIONS[self.name]
        argument = self.argument.compile()
        return lambda time: function(argument(time))

    def __repr__(self):
        return "{}({!r})".format(self.name, self.argument)


class Expression:
    def __init__(self, tree):
        self.tree = tree

    @classmethod
    def parse(cls, text):
        parser = ExpressionParser(text)
        tree = parser.parse_sum()
        parser.skip_space()
        if parser.peek() is not None:
            raise Rejected("unexpected trailing input at character {}".format(parser.position))
        return cls(tree)

    def evaluate(self, time):
        return float(self.tree.evaluate(time))

    def compile(self):
        tree = self.tree.compile()
        return lambda time: float(tree(time))

    def __repr__(self):
        return "Expression({!r})".format(self.tree)


def _is_digit(character):
    return character is not None and "0" <= character <= "9"


def _is_letter(character):
    return character is not None and ("a" <= character <= "z" or "A" <= character <= "Z")


class ExpressionParser:
    def __init__(self, text):
        self.text = text
        self.position = 0

    def peek(self):
        return self.text[self.position] if self.position < len(self.text) else None

    def skip_space(self):
        while self.peek() is not None and self.peek() in wire.WHITESPACE:
            self.position += 1

    def consume(self, expected):
        self.skip_space()
        if self.peek() == expected:
            self.position += 1
            return True
        return False

    def parse_sum(self):
        left = self.parse_product()
        while True:
            if self.consume("+"):
                left = Binary("+", left, self.parse_product())
            elif self.consume("-"):
                left = Binary("-", left, self.parse_product())
            else:
                return left

    def parse_product(self):
        left = self.parse_power()
        while True:
            if self.consume("*"):
                left = Binary("*", left, self.parse_power())
            elif self.consume("/"):
                left = Binary("/", left, self.parse_power())
            else:
                return left

    def parse_power(self):
        left = self.parse_unary()
        if self.consume("^"):
            return Binary("^", left, self.parse_power())
        return left

    def parse_unary(self):
        if self.consume("-"):
            return Negate(self.parse_unary())
        return self.parse_atom()

    def parse_atom(self):
        self.skip_space()
        if self.consume("("):
            inner = self.parse_sum()
            if not self.consume(")"):
                raise Rejected("expected ')' at character {}".format(self.position))
            return inner
        if _is_digit(self.peek()) or self.peek() == ".":
            return self.parse_number()
        if _is_letter(self.peek()):
            return self.parse_identifier()
        raise Rejected("expected expression at character {}".format(self.position))

    def skip_digits(self):
        start = self.position
        while _is_digit(self.peek()):
            self.position += 1
        return self.position > start

    def parse_number(self):
        start = self.position
        has_digit = self.skip_digits()
        if self.peek() == ".":
            self.position += 1
            has_digit = self.skip_digits() or has_digit
        if not has_digit:
            raise Rejected("invalid number at character {}".format(start))
        if self.peek() in ("e", "E"):
            self.position += 1
            if self.peek() in ("+", "-"):
                self.position += 1
            if not self.skip_digits():
                raise Rejected("invalid exponent at character {}".format(start))
        return Number(float(self.text[start:self.position]))

    def parse_identifier(self):
        start = self.position
        while _is_letter(self.peek()):
            self.position += 1
        name = self.text[start:self.position]
        if name == "t":
            return Time()
        if name not in FUNCTIONS:
            raise Rejected("unknown identifier '{}'".format(name))
        if not self.consume("("):
            raise Rejected("expected '(' after function '{}'".format(name))
        argument = self.parse_sum()
        if not self.consume(")"):
            raise Rejected("expected ')' after function '{}'".format(name))
        return Call(name, argument)
