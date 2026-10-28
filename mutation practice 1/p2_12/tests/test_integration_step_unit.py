import time

import support
from pendularm.integration import Expression, State, step
from pendularm.nodes.arm_sim_node.integration_step import handle


def generic_run(function, method, dt, steps, x0, xdot0):
    expression = Expression.parse(function)
    state = State(x0, xdot0)
    t = 0.0
    positions = [state.position]
    for _ in range(steps):
        state = step(method, t, state, dt, lambda at, x, v: expression.evaluate(at))
        t += dt
        positions.append(state.position)
    return positions, state.velocity


def test_integration_step_samples_rejections_generic_parity_and_speed():
    reply = handle(support.args('{"function":"1","x0":2,"xdot0":3,"dt":0.5,"steps":4,"integrator":"euler"}'))
    assert reply.result is True and reply.status == "", reply
    assert reply.values["times"] == [0.0, 0.5, 1.0, 1.5, 2.0], reply.values
    assert reply.values["positions"] == [2.0, 3.5, 5.25, 7.25, 9.5], reply.values
    assert reply.values["velocities"] == [3.0, 3.5, 4.0, 4.5, 5.0], reply.values
    defaulted = handle(support.args('{"function":"t","x0":4,"dt":0.1,"steps":1,"integrator":"rk4"}'))
    assert defaulted.values["velocities"][0] == 0.0 and defaulted.values["positions"][0] == 4.0, defaulted
    for request in [
        '{"function":"wat(t)","x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"function":"(t","x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"function":"","x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"x0":0,"dt":1,"steps":1,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":0,"steps":1,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":-0.1,"steps":1,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":1,"steps":0,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":1,"steps":1.5,"integrator":"euler"}',
        '{"function":"t","x0":0,"dt":1,"steps":1,"integrator":"bogus"}',
        '{"function":"t","x0":0,"dt":1,"steps":1}',
        '{"function":"t","x0":"0","dt":1,"steps":1,"integrator":"euler"}',
    ]:
        rejected = handle(support.args(request))
        assert rejected.result is False and rejected.status, request
    assert handle(support.args('{"function":"t","x0":0,"dt":1,"steps":1,"integrator":"verlet"}')).result is True
    for method in ("euler", "midpoint", "verlet", "rk4"):
        for function, dt in (("sin(3*t)*t - 2", 0.1), ("1/(t-0.3)", 0.1), ("-9.81", 0.0137), ("t^2 - 3", 0.07)):
            for x0, xdot0 in ((0.5, -1.0), (0.0, 0.0)):
                reply = handle({"function": function, "x0": x0, "xdot0": xdot0, "dt": dt, "steps": 12, "integrator": method})
                positions, velocity = generic_run(function, method, dt, 12, x0, xdot0)
                assert reply.values["positions"] == positions and reply.values["velocities"][-1] == velocity, (method, function)
    started = time.monotonic()
    large = handle({"function": "sin(t)*cos(2*t) - t^2/3 + 4", "dt": 0.0001, "steps": 100000, "integrator": "rk4"})
    assert large.result is True and len(large.values["times"]) == 100001 and time.monotonic() - started < 1.5
