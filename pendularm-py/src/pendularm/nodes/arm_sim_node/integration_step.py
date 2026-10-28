import math

from pendularm.integration import Expression, State, parse_integrator
from pendularm.lib import wire
from pendularm.lib.errors import Rejected
from pendularm.lib.services import err, has_field, number, ok

U64_MAX = float(2 ** 64 - 1)


def handle(args):
    try:
        return ok(simulate(*parse_request(args)))
    except Rejected as error:
        return err(error)


def parse_request(args):
    function_text = wire.text(wire.field(args, "function"))
    if function_text is None:
        raise Rejected("'function' must be a string")
    try:
        function = Expression.parse(function_text)
    except Rejected as error:
        raise Rejected("invalid function: {}".format(error)) from None
    x0 = number(args, "x0") if has_field(args, "x0") else 0.0
    xdot0 = number(args, "xdot0") if has_field(args, "xdot0") else 0.0
    dt = number(args, "dt")
    if dt <= 0.0:
        raise Rejected("'dt' must be positive")
    steps = wire.number(wire.field(args, "steps"))
    if steps is None or not math.isfinite(steps) or steps <= 0 or steps != int(steps) or steps > U64_MAX:
        raise Rejected("'steps' must be a positive integer")
    integrator = parse_integrator(wire.text(wire.field(args, "integrator")))
    if integrator is None:
        raise Rejected("'integrator' must be one of euler, midpoint, verlet, or rk4")
    return function, State(x0, xdot0), dt, int(steps), integrator


def simulate(function, state, dt, steps, integrator):
    acceleration = function.compile()
    advance = ADVANCE[integrator]
    time = 0.0
    position = state.position
    velocity = state.velocity
    times = [time]
    positions = [position]
    velocities = [velocity]
    current = acceleration(time)
    for _ in range(steps):
        position, velocity, current = advance(acceleration, time, position, velocity, dt, current)
        time += dt
        times.append(time)
        positions.append(position)
        velocities.append(velocity)
    return {"times": times, "positions": positions, "velocities": velocities}


def _euler(acceleration, time, position, velocity, dt, current):
    return position + velocity * dt, velocity + current * dt, acceleration(time + dt)


def _midpoint(acceleration, time, position, velocity, dt, current):
    half = dt * 0.5
    middle = acceleration(time + half)
    mid_velocity = velocity + current * half
    return position + mid_velocity * dt, velocity + middle * dt, acceleration(time + dt)


def _verlet(acceleration, time, position, velocity, dt, current):
    following = acceleration(time + dt)
    return (position + velocity * dt + 0.5 * current * dt * dt,
            velocity + 0.5 * (current + following) * dt, following)


def _rk4(acceleration, time, position, velocity, dt, current):
    half = dt * 0.5
    middle = acceleration(time + half)
    velocity2 = velocity + current * half
    velocity3 = velocity + middle * half
    velocity4 = velocity + middle * dt
    following = acceleration(time + dt)
    return (position + dt * (velocity + 2.0 * velocity2 + 2.0 * velocity3 + velocity4) / 6.0,
            velocity + dt * (current + 2.0 * middle + 2.0 * middle + following) / 6.0, following)


ADVANCE = {"euler": _euler, "midpoint": _midpoint, "verlet": _verlet, "rk4": _rk4}
