import math

import support
from pendularm.integration import Expression, State
from pendularm.lib import wire
from pendularm.nodes.arm_sim_node.integration_step import simulate


def rejection(text):
    try:
        wire.decode(text)
    except wire.WireError as error:
        return str(error)
    raise AssertionError("{!r} unexpectedly decoded".format(text))


def test_wire_follows_rust_json_rules_on_fast_and_exact_paths():
    printed = [(1.0, "1"), (-0.0, "-0"), (1e-7, "0.0000001"), (1.5e21, "1500000000000000000000"), (0.1, "0.1"),
               (math.nan, "NaN"), (math.inf, "Infinity"), (-math.inf, "-Infinity"), ("a\bb\fc\x01\"", '"a\\u0008b\\u000cc\\u0001\\""')]
    for value, text in printed:
        assert wire.encode(value) == text and wire.encode([value, {"k": value}]) == "[{0},{{\"k\":{0}}}]".format(text), value
    duplicated = wire.decode('{"a":1,"b":[1e2,-0,12345678901234567890,NaN,-Infinity],"a":2} trailing')
    assert duplicated["a"] == 1 and math.isnan(duplicated["b"][3]), duplicated
    assert wire.encode(duplicated) == '{"a":1,"b":[100,-0,12345678901234567000,NaN,-Infinity],"a":2}', wire.encode(duplicated)
    assert wire.decode('"\\ud83d"') == "�" and wire.decode("　 7  ") == 7
    assert rejection('{"a":') == "JSON parse error: unexpected character None"
    assert rejection("[1,]") == "JSON parse error: unexpected character Some(']')"
    assert rejection("") == "JSON parse error: unexpected character None"
    for function in ("sin(t)*cos(2*t) - t^2/3 + 4", "0"):
        values = simulate(Expression.parse(function), State(0.0, -0.0), 0.0001, 20000, "rk4")
        assert wire.encode(values) == wire.exact_encode(values), function
    assert wire.number(10 ** 400) == math.inf and wire.number(True) is None
