import math

import support
from astar_project.lib import wire


def rejection(text):
    try:
        wire.decode(text)
    except wire.WireError as error:
        return str(error)
    raise AssertionError("{!r} unexpectedly decoded".format(text))


def test_wire_follows_rust_json_rules_on_fast_and_exact_paths():
    printed = [(1.0, "1"), (-0.0, "-0"), (1e-7, "0.0000001"), (1.5e21, "1500000000000000000000"), (0.1, "0.1"),
               (math.nan, "0"), (math.inf, "0"), ("a\bb\fc\x01\"", '"a\\u0008b\\u000cc\\u0001\\""')]
    for value, text in printed:
        assert wire.encode(value) == text and wire.encode([value, {"k": value}]) == "[{0},{{\"k\":{0}}}]".format(text), value
    duplicated = wire.decode('{"a":1,"b":[1e2,-0,12345678901234567890],"a":2} trailing')
    assert duplicated["a"] == 1, duplicated
    assert wire.encode(duplicated) == '{"a":1,"b":[100,-0,12345678901234567000],"a":2}', wire.encode(duplicated)
    assert wire.decode('"\\ud83d"') == "�" and wire.decode("　 7  ") == 7
    assert rejection("NaN") == "JSON parse error: unexpected character Some('N')"
    assert rejection('{"a":') == "JSON parse error: unexpected character None"
    assert rejection("[1,]") == "JSON parse error: unexpected character Some(']')"
    poses = [support.pose(index * 0.25 - 3.0, 1e-5 * index) for index in range(5000)]
    assert wire.encode({"poses": poses}) == wire.exact_encode({"poses": poses})
    assert wire.number(10 ** 400) == math.inf and wire.number(True) is None
