import math

import support
from pendularm.integration import Expression, State, step
from pendularm.lib.errors import Rejected


def evaluate(text, t):
    return Expression.parse(text).evaluate(t)


def run(method, f, dt, steps):
    state = State(0.0, 0.0)
    for k in range(steps):
        state = step(method, k * dt, state, dt, lambda t, x, v: f(t))
    return state


def test_expression_parser_precedence_and_rejections():
    cases = [
        ("t^2 + 3*t - 1", 2.0, 9.0), ("-t + 1", 2.0, -1.0), ("-t^2", 2.0, 4.0), ("2^3^2", 0.0, 512.0),
        ("2^-1", 0.0, 0.5), ("10 - 4 - 3", 0.0, 3.0), ("16 / 4 / 2", 0.0, 2.0), ("2 + 3 * 4", 0.0, 14.0),
        ("2 * 3 ^ 2", 0.0, 18.0), ("(2 + 3) * -(4)", 0.0, -20.0), ("--t", 3.0, 3.0), (" 1.5e1 + .5 ", 0.0, 15.5),
        ("sin(t)^2 + cos(t)^2", 0.7, 1.0), ("tan(0) + exp(0) + sqrt(9) + ln(exp(2)) + abs(-4)", 0.0, 10.0),
    ]
    for text, t, expected in cases:
        assert support.close(evaluate(text, t), expected, 1e-12), (text, evaluate(text, t), expected)
    assert math.isnan(evaluate("sqrt(t)", -1.0))
    assert math.isinf(evaluate("1/t", 0.0))
    for text in ["", "   ", "(", "(t", "t)", "()", "sin(t", "sin t", "sin", "x", "foo(t)", "1 2", "t t",
                 "2t", "t +", "* t", "t ^", "t $ 1", "1e", "t,1"]:
        try:
            Expression.parse(text)
        except Rejected:
            continue
        raise AssertionError("{!r} unexpectedly parsed".format(text))


def test_integrators_evaluate_substages_at_their_own_times_and_beat_euler():
    for method, position in [("euler", 0.0), ("midpoint", 0.5), ("verlet", 0.5), ("rk4", 0.5)]:
        state = run(method, lambda t: 1.0, 1.0, 1)
        assert support.close(state.position, position, 1e-12) and support.close(state.velocity, 1.0, 1e-12), (method, state)
    assert support.close(run("midpoint", lambda t: t, 1.0, 1).velocity, 0.5, 1e-12)
    assert support.close(run("verlet", lambda t: t, 1.0, 1).velocity, 0.5, 1e-12)
    rk4 = run("rk4", lambda t: t, 1.0, 1)
    assert support.close(rk4.position, 1.0 / 6.0, 1e-12) and support.close(rk4.velocity, 0.5, 1e-12), rk4
    for f, exact in [(lambda t: t, lambda t: t ** 3 / 6.0), (math.sin, lambda t: t - math.sin(t))]:
        error = {method: abs(run(method, f, 0.1, 20).position - exact(2.0)) for method in ("euler", "midpoint", "verlet", "rk4")}
        assert error["midpoint"] < error["euler"] / 10.0 and error["verlet"] < error["euler"] / 10.0, error
        assert error["rk4"] < 1e-6 and error["rk4"] < error["midpoint"], error
