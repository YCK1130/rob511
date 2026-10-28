import math

from pendularm.lib import wire
from pendularm.lib.errors import Rejected
from pendularm.lib.services import has_field, ok, optional_number, parse_numbers, rejected


def joint_names(links):
    return ["joint{}".format(index) for index in range(1, links + 1)]


def joint_states_message(arm):
    seconds = max(arm.time, 0.0)
    whole = math.floor(seconds)
    nanosec = min(math.floor((seconds - whole) * 1e9), 999999999)
    return {
        "header": {"stamp": {"sec": whole, "nanosec": nanosec}, "frame_id": ""},
        "name": joint_names(arm.links()),
        "position": list(arm.position),
        "velocity": list(arm.velocity),
        "effort": list(arm.effort),
    }


def parse_joint_state(message):
    positions = parse_numbers(wire.field(message, "position"))
    stamp = wire.field(wire.field(message, "header"), "stamp")
    sec = wire.number(wire.field(stamp, "sec"))
    nanosec = wire.number(wire.field(stamp, "nanosec"))
    if positions is None or sec is None or nanosec is None:
        return None
    return positions, sec + nanosec * 1e-9


def joint_trajectory_message(positions):
    zero_stamp = {"sec": 0, "nanosec": 0}
    return {
        "header": {"stamp": dict(zero_stamp), "frame_id": ""},
        "joint_names": joint_names(len(positions)),
        "points": [{
            "positions": list(positions),
            "velocities": [0.0] * len(positions),
            "accelerations": [],
            "time_from_start": dict(zero_stamp),
        }],
    }


def apply_joint_trajectory(arm, message):
    points = wire.array(wire.field(message, "points"))
    if not points:
        return
    point = points[-1]
    positions = parse_numbers(wire.field(point, "positions"))
    if positions is None:
        return
    velocities = parse_numbers(wire.field(point, "velocities")) or []
    try:
        arm.set_setpoint(positions, velocities)
    except Rejected:
        pass


def parse_lengths(values):
    return parse_numbers(wire.field(values, "lengths"))


def optional_array(args, name):
    if not has_field(args, name):
        return None
    items = wire.array(args[name])
    if items is None:
        raise Rejected("'{}' must be an array".format(name))
    numbers = [wire.number(item) for item in items]
    if any(value is None or not math.isfinite(value) for value in numbers):
        raise Rejected("'{}' must contain finite numbers".format(name))
    return numbers


class Problems:
    def __init__(self):
        self.messages = []

    def parse(self, parser, *arguments):
        try:
            return parser(*arguments)
        except Rejected as error:
            self.messages.append(str(error))
            return None

    def apply(self, change, *arguments):
        try:
            change(*arguments)
        except Rejected as error:
            self.messages.append(str(error))

    def finish(self, values):
        if self.messages:
            return rejected("; ".join(self.messages), values)
        return ok(values)


def params_values(arm):
    return {"gravity": arm.params.gravity, "masses": list(arm.params.masses), "lengths": list(arm.params.lengths)}


def set_params(arm, args):
    problems = Problems()
    gravity = problems.parse(optional_number, args, "gravity")
    masses = problems.parse(optional_array, args, "masses")
    lengths = problems.parse(optional_array, args, "lengths")
    problems.apply(arm.set_parameters, gravity, masses, lengths)
    return problems.finish(params_values(arm))


def integrator_values(arm):
    return {"method": arm.integrator, "timestep": arm.timestep}


def optional_text(args, name):
    if not has_field(args, name):
        return None
    value = wire.text(args[name])
    if value is None:
        raise Rejected("'{}' must be a string".format(name))
    return value


def set_integrator(arm, args):
    problems = Problems()
    method = problems.parse(optional_text, args, "method")
    timestep = problems.parse(optional_number, args, "timestep")
    problems.apply(arm.set_integrator, method, timestep)
    return problems.finish(integrator_values(arm))


def _toggle(args, current, apply, field_name):
    if not has_field(args, "data"):
        return ok({field_name: current()})
    value = args["data"]
    if not isinstance(value, bool):
        return rejected("'data' must be a boolean", {field_name: current()})
    apply(value)
    return ok({field_name: current()})


def pause(arm, args):
    return _toggle(args, lambda: arm.paused, lambda value: setattr(arm, "paused", value), "paused")


def reset(arm, args):
    arm.reset()
    return ok({"position": list(arm.position), "velocity": list(arm.velocity)})


def pid_enable(arm, args):
    return _toggle(args, lambda: arm.pid.enabled, arm.pid.set_enabled, "enabled")


def gains_values(arm):
    return {"kp": list(arm.pid.kp), "ki": list(arm.pid.ki), "kd": list(arm.pid.kd)}


def pid_set_gains(arm, args):
    problems = Problems()
    kp = problems.parse(optional_array, args, "kp")
    ki = problems.parse(optional_array, args, "ki")
    kd = problems.parse(optional_array, args, "kd")
    problems.apply(arm.set_gains, kp, ki, kd)
    return problems.finish(gains_values(arm))


def apply_force(arm, args):
    try:
        fx = optional_number(args, "fx")
        fy = optional_number(args, "fy")
        arm.apply_impulse(fx or 0.0, fy or 0.0)
    except Rejected as error:
        return rejected(error, {"velocity": list(arm.velocity)})
    return ok({"velocity": list(arm.velocity)})


def effort_limit_values(arm):
    return {"max_effort": list(arm.effort_limit)}


def parse_effort_limits(arm, value):
    if value is None:
        return [None] * arm.links()
    items = wire.array(value)
    if items is None:
        raise Rejected("max_effort must be an array or null")
    limits = []
    for item in items:
        if item is None:
            limits.append(None)
            continue
        limit = wire.number(item)
        if limit is None:
            raise Rejected("max_effort entries must be numbers or null")
        limits.append(limit)
    return limits


def set_effort_limit(arm, args):
    if not has_field(args, "max_effort"):
        return ok(effort_limit_values(arm))
    try:
        arm.set_effort_limit(parse_effort_limits(arm, args["max_effort"]))
    except Rejected as error:
        return rejected(error, effort_limit_values(arm))
    return ok(effort_limit_values(arm))


ARM_CONTROL_SERVICES = {
    "/arm_sim/set_params": set_params,
    "/arm_sim/set_integrator": set_integrator,
    "/arm_sim/pause": pause,
    "/arm_sim/reset": reset,
    "/pid_controller/enable": pid_enable,
    "/pid_controller/set_gains": pid_set_gains,
}

VISUALIZER_ONLY_SERVICES = {
    "/arm_sim/apply_force": apply_force,
    "/arm_sim/set_effort_limit": set_effort_limit,
}


def handle(arm, service, args):
    handler = ARM_CONTROL_SERVICES.get(service) or VISUALIZER_ONLY_SERVICES.get(service)
    if handler is None:
        return None
    return handler(arm, args)
