import bisect
import json
import math
import re
import weakref
from decimal import Decimal

NON_FINITE_LITERALS = False
WHITESPACE = frozenset(
    "\t\n\x0b\x0c\r \x85\xa0\u1680\u2000\u2001\u2002\u2003\u2004\u2005\u2006\u2007\u2008\u2009\u200a"
    "\u2028\u2029\u202f\u205f\u3000")
ESCAPES = {'"': '"', "\\": "\\", "/": "/", "n": "\n", "t": "\t", "r": "\r", "b": "\b", "f": "\f"}
CHAR_DEBUG = {"\t": "\\t", "\r": "\\r", "\n": "\\n", "'": "\\'", "\\": "\\\\", "\0": "\\0"}
NUMBER_CHARS = frozenset("0123456789")
EXACT_OBJECT_LIMIT = 64 * 1024
INTEGRAL_FLOAT = re.compile(r"\.0(?![0-9])")
NEGATIVE_ZERO = re.compile(r"-0(?![0-9.])")
FORMFEED_OR_BACKSPACE = re.compile(r"\\[bf]")
EXACT_INTEGER_DIGITS = 15
SURROGATE_ESCAPE = re.compile(r"\\u[dD][89a-fA-F]")
STRING_TOKEN = re.compile(r'"[^"\\]*(?:\\.[^"\\]*)*"')
NUMBER_MARKERS = (re.compile(r"e[+-]"), INTEGRAL_FLOAT)
NUMBER_TOKEN_CHARS = frozenset("0123456789.+-e")
STRING_ESCAPE = re.compile(r"\\(.)")
RUST_ESCAPES = {"b": "\\u0008", "f": "\\u000c"}


class WireError(ValueError):
    pass


class JsonObject(dict):
    __slots__ = ("pairs", "__weakref__")


LIVE_DUPLICATE_OBJECTS = weakref.WeakValueDictionary()


def is_blank(line):
    return all(character in WHITESPACE for character in line)


def char_debug(character):
    if character is None:
        return "None"
    if character in CHAR_DEBUG:
        return "Some('{}')".format(CHAR_DEBUG[character])
    if character.isprintable():
        return "Some('{}')".format(character)
    return "Some('\\u{{{:x}}}')".format(ord(character))


class Parser:
    def __init__(self, text):
        self.text = text
        self.position = 0

    def fail(self, reason):
        raise WireError("JSON parse error: {}".format(reason))

    def peek(self):
        return self.text[self.position] if self.position < len(self.text) else None

    def bump(self):
        character = self.peek()
        if character is not None:
            self.position += 1
        return character

    def skip_whitespace(self):
        while self.peek() is not None and self.peek() in WHITESPACE:
            self.position += 1

    def expect(self, expected):
        found = self.bump()
        if found != expected:
            self.fail("expected '{}', found {}".format(expected, char_debug(found)))

    def value(self):
        self.skip_whitespace()
        character = self.peek()
        if character == "{":
            return self.object()
        if character == "[":
            return self.array()
        if character == '"':
            return self.string()
        if character == "t":
            return self.literal("true", True)
        if character == "f":
            return self.literal("false", False)
        if character == "n":
            return self.literal("null", None)
        if NON_FINITE_LITERALS:
            if character == "N":
                return self.literal("NaN", math.nan)
            if character == "I":
                return self.literal("Infinity", math.inf)
            if character == "-" and self.text[self.position + 1:self.position + 2] == "I":
                self.bump()
                return self.literal("Infinity", -math.inf)
        if character is not None and (character == "-" or character in NUMBER_CHARS):
            return self.number()
        self.fail("unexpected character {}".format(char_debug(character)))

    def literal(self, word, result):
        for expected in word:
            self.expect(expected)
        return result

    def object(self):
        self.expect("{")
        pairs = []
        self.skip_whitespace()
        if self.peek() == "}":
            self.bump()
            return {}
        while True:
            self.skip_whitespace()
            key = self.string()
            self.skip_whitespace()
            self.expect(":")
            pairs.append((key, self.value()))
            self.skip_whitespace()
            found = self.bump()
            if found == ",":
                continue
            if found == "}":
                return _object_from_pairs(pairs)
            self.fail("expected ',' or '}}', found {}".format(char_debug(found)))

    def array(self):
        self.expect("[")
        items = []
        self.skip_whitespace()
        if self.peek() == "]":
            self.bump()
            return items
        while True:
            items.append(self.value())
            self.skip_whitespace()
            found = self.bump()
            if found == ",":
                continue
            if found == "]":
                return items
            self.fail("expected ',' or ']', found {}".format(char_debug(found)))

    def string(self):
        self.expect('"')
        pieces = []
        while True:
            character = self.bump()
            if character == '"':
                return "".join(pieces)
            if character is None:
                self.fail("unterminated string")
            if character != "\\":
                pieces.append(character)
                continue
            escape = self.bump()
            if escape in ESCAPES:
                pieces.append(ESCAPES[escape])
            elif escape == "u":
                pieces.append(self.unicode_escape())
            else:
                self.fail("bad escape {}".format(char_debug(escape)))

    def unicode_escape(self):
        code = 0
        for _ in range(4):
            digit = self.bump()
            if digit is None or digit not in "0123456789abcdefABCDEF":
                self.fail("bad unicode escape")
            code = code * 16 + int(digit, 16)
        if 0xD800 <= code <= 0xDFFF:
            return "\ufffd"
        return chr(code)

    def digits(self):
        while self.peek() is not None and self.peek() in NUMBER_CHARS:
            self.bump()

    def number(self):
        start = self.position
        if self.peek() == "-":
            self.bump()
        self.digits()
        if self.peek() == ".":
            self.bump()
            self.digits()
        if self.peek() in ("e", "E"):
            self.bump()
            if self.peek() in ("+", "-"):
                self.bump()
            self.digits()
        literal = self.text[start:self.position]
        try:
            return float(literal)
        except ValueError:
            self.fail("bad number '{}': invalid float literal".format(literal))


def _object_from_pairs(pairs):
    result = dict(pairs)
    if len(result) == len(pairs):
        return result
    duplicated = JsonObject(reversed(pairs))
    duplicated.pairs = pairs
    LIVE_DUPLICATE_OBJECTS[id(duplicated)] = duplicated
    return duplicated


def _integer(token):
    if len(token) > EXACT_INTEGER_DIGITS or token == "-0":
        return float(token)
    return int(token)


def _needs_reformat(text):
    return bool(INTEGRAL_FLOAT.search(text) or NEGATIVE_ZERO.search(text) or "e+" in text or "e-" in text
                or FORMFEED_OR_BACKSPACE.search(text))


def _constant(name):
    if NON_FINITE_LITERALS:
        return {"NaN": math.nan, "Infinity": math.inf, "-Infinity": -math.inf}[name]
    raise WireError(name)


def decode(text):
    if not SURROGATE_ESCAPE.search(text):
        pairs_hook = _object_from_pairs if len(text) <= EXACT_OBJECT_LIMIT else None
        try:
            return json.loads(text, object_pairs_hook=pairs_hook, parse_int=_integer, parse_constant=_constant)
        except (ValueError, RecursionError):
            pass
    parser = Parser(text)
    parser.skip_whitespace()
    try:
        return parser.value()
    except RecursionError:
        raise WireError("JSON parse error: nesting too deep") from None


def format_number(value):
    value = float(value)
    if math.isnan(value):
        return "NaN" if NON_FINITE_LITERALS else "0"
    if math.isinf(value):
        if not NON_FINITE_LITERALS:
            return "0"
        return "Infinity" if value > 0 else "-Infinity"
    if value == 0:
        return "-0" if math.copysign(1.0, value) < 0 else "0"
    text = repr(value)
    if "e" in text:
        return format(Decimal(text), "f")
    return text[:-2] if text.endswith(".0") else text


def format_string(value):
    pieces = ['"']
    for character in value:
        if character == '"':
            pieces.append('\\"')
        elif character == "\\":
            pieces.append("\\\\")
        elif character == "\n":
            pieces.append("\\n")
        elif character == "\r":
            pieces.append("\\r")
        elif character == "\t":
            pieces.append("\\t")
        elif ord(character) < 0x20:
            pieces.append("\\u{:04x}".format(ord(character)))
        else:
            pieces.append(character)
    pieces.append('"')
    return "".join(pieces)


def _rust_escape(match):
    return RUST_ESCAPES.get(match.group(1), match.group(0))


def _number_span(text, position):
    start = position
    while start > 0 and text[start - 1] in NUMBER_TOKEN_CHARS:
        start -= 1
    end = position
    while end < len(text) and text[end] in NUMBER_TOKEN_CHARS:
        end += 1
    return start, end


def _reformat(text):
    strings = [match.span() for match in STRING_TOKEN.finditer(text)]
    string_starts = [start for start, _ in strings]
    edits = {}
    for start, end in strings:
        token = text[start:end]
        if "\\b" in token or "\\f" in token:
            edits[start, end] = STRING_ESCAPE.sub(_rust_escape, token)
    for marker in NUMBER_MARKERS:
        for match in marker.finditer(text):
            position = match.start()
            index = bisect.bisect_right(string_starts, position) - 1
            if index >= 0 and position < strings[index][1]:
                continue
            start, end = _number_span(text, position)
            edits[start, end] = format_number(float(text[start:end]))
    pieces = []
    last = 0
    for start, end in sorted(edits):
        pieces.append(text[last:start])
        pieces.append(edits[start, end])
        last = end
    pieces.append(text[last:])
    return "".join(pieces)


def encode(value):
    if not LIVE_DUPLICATE_OBJECTS:
        try:
            text = json.dumps(value, separators=(",", ":"), ensure_ascii=False, allow_nan=False, check_circular=False)
        except (ValueError, TypeError):
            return exact_encode(value)
        if _needs_reformat(text):
            return _reformat(text)
        return text
    return exact_encode(value)


def exact_encode(value):
    if value is None:
        return "null"
    if value is True:
        return "true"
    if value is False:
        return "false"
    if isinstance(value, (int, float)):
        try:
            return format_number(value)
        except OverflowError:
            return format_number(math.inf if value > 0 else -math.inf)
    if isinstance(value, str):
        return format_string(value)
    if isinstance(value, JsonObject):
        return "{" + ",".join(format_string(str(key)) + ":" + exact_encode(item) for key, item in value.pairs) + "}"
    if isinstance(value, dict):
        return "{" + ",".join(format_string(str(key)) + ":" + exact_encode(item) for key, item in value.items()) + "}"
    if isinstance(value, (list, tuple)):
        return "[" + ",".join(exact_encode(item) for item in value) + "]"
    raise TypeError("cannot send {!r} as JSON".format(value))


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
