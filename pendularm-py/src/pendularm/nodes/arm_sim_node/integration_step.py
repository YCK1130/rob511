import math

from pendularm import wire
from pendularm.errors import Rejected
from pendularm.integration import Expression, State, parse_integrator, step
from pendularm.services import err, has_field, number, ok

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
    time = 0.0
    times = [time]
    positions = [state.position]
    velocities = [state.velocity]
    for _ in range(steps):
        state = step(integrator, time, state, dt, lambda t, x, v: function.evaluate(t))
        time += dt
        times.append(time)
        positions.append(state.position)
        velocities.append(state.velocity)
    return {"times": times, "positions": positions, "velocities": velocities}
