use std::fmt;

#[derive(Debug, Clone, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

impl Json {
    pub fn obj(fields: Vec<(&str, Json)>) -> Json {
        Json::Object(
            fields
                .into_iter()
                .map(|(k, v)| (k.to_string(), v))
                .collect(),
        )
    }

    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Object(fields) => fields.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::String(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Json::Number(n) => Some(*n),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(value) => Some(*value),
            _ => None,
        }
    }

    pub fn as_array(&self) -> Option<&Vec<Json>> {
        match self {
            Json::Array(a) => Some(a),
            _ => None,
        }
    }
}

impl fmt::Display for Json {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Json::Null => write!(f, "null"),
            Json::Bool(b) => write!(f, "{}", b),
            Json::Number(n) => {
                if n.is_finite() {
                    write!(f, "{}", n)?;
                    Ok(())
                } else {
                    write!(f, "0")?;
                    Ok(())
                }
            }
            Json::String(s) => write_json_string(f, s),
            Json::Array(items) => {
                write!(f, "[")?;
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        write!(f, ",")?;
                    }
                    write!(f, "{}", item)?;
                }
                write!(f, "]")?;
                Ok(())
            }
            Json::Object(fields) => {
                write!(f, "{{")?;
                for (i, (k, v)) in fields.iter().enumerate() {
                    if i > 0 {
                        write!(f, ",")?;
                    }
                    write_json_string(f, k)?;
                    write!(f, ":{}", v)?;
                }
                write!(f, "}}")?;
                Ok(())
            }
        }
    }
}

fn write_json_string(f: &mut fmt::Formatter<'_>, s: &str) -> fmt::Result {
    write!(f, "\"")?;
    for c in s.chars() {
        match c {
            '"' => write!(f, "\\\"")?,
            '\\' => write!(f, "\\\\")?,
            '\n' => write!(f, "\\n")?,
            '\r' => write!(f, "\\r")?,
            '\t' => write!(f, "\\t")?,
            c if (c as u32) < 0x20 => write!(f, "\\u{:04x}", c as u32)?,
            c => write!(f, "{}", c)?,
        }
    }
    write!(f, "\"")?;
    Ok(())
}

#[derive(Debug)]
pub struct ParseError(pub String);

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "JSON parse error: {}", self.0)?;
        Ok(())
    }
}

pub fn parse(input: &str) -> Result<Json, ParseError> {
    let mut p = Parser {
        chars: input.chars().collect(),
        pos: 0,
    };
    p.skip_ws();
    let value = p.parse_value()?;
    p.skip_ws();
    Ok(value)
}

struct Parser {
    chars: Vec<char>,
    pos: usize,
}

impl Parser {
    fn peek(&self) -> Option<char> {
        self.chars.get(self.pos).copied()
    }

    fn bump(&mut self) -> Option<char> {
        let c = self.peek();
        if c.is_some() {
            self.pos += 1;
        }
        c
    }

    fn skip_ws(&mut self) {
        while let Some(c) = self.peek() {
            if c.is_whitespace() {
                self.pos += 1;
            } else {
                break;
            }
        }
    }

    fn expect(&mut self, expected: char) -> Result<(), ParseError> {
        match self.bump() {
            Some(c) if c == expected => Ok(()),
            other => Err(ParseError(format!(
                "expected '{}', found {:?}",
                expected, other
            ))),
        }
    }

    fn parse_value(&mut self) -> Result<Json, ParseError> {
        self.skip_ws();
        match self.peek() {
            Some('{') => self.parse_object(),
            Some('[') => self.parse_array(),
            Some('"') => Ok(Json::String(self.parse_string()?)),
            Some('t') => self.parse_literal("true", Json::Bool(true)),
            Some('f') => self.parse_literal("false", Json::Bool(false)),
            Some('n') => self.parse_literal("null", Json::Null),
            Some(c) if c == '-' || c.is_ascii_digit() => self.parse_number(),
            other => Err(ParseError(format!("unexpected character {:?}", other))),
        }
    }

    fn parse_literal(&mut self, lit: &str, value: Json) -> Result<Json, ParseError> {
        for expected in lit.chars() {
            self.expect(expected)?;
        }
        Ok(value)
    }

    fn parse_object(&mut self) -> Result<Json, ParseError> {
        self.expect('{')?;
        let mut fields = Vec::new();
        self.skip_ws();
        if self.peek() == Some('}') {
            self.bump();
            return Ok(Json::Object(fields));
        }
        loop {
            self.skip_ws();
            let key = self.parse_string()?;
            self.skip_ws();
            self.expect(':')?;
            let value = self.parse_value()?;
            fields.push((key, value));
            self.skip_ws();
            match self.bump() {
                Some(',') => continue,
                Some('}') => break,
                other => {
                    return Err(ParseError(format!(
                        "expected ',' or '}}', found {:?}",
                        other
                    )))
                }
            }
        }
        Ok(Json::Object(fields))
    }

    fn parse_array(&mut self) -> Result<Json, ParseError> {
        self.expect('[')?;
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(']') {
            self.bump();
            return Ok(Json::Array(items));
        }
        loop {
            let value = self.parse_value()?;
            items.push(value);
            self.skip_ws();
            match self.bump() {
                Some(',') => continue,
                Some(']') => break,
                other => {
                    return Err(ParseError(format!(
                        "expected ',' or ']', found {:?}",
                        other
                    )))
                }
            }
        }
        Ok(Json::Array(items))
    }

    fn parse_string(&mut self) -> Result<String, ParseError> {
        self.expect('"')?;
        let mut s = String::new();
        loop {
            match self.bump() {
                Some('"') => break,
                Some('\\') => match self.bump() {
                    Some('"') => s.push('"'),
                    Some('\\') => s.push('\\'),
                    Some('/') => s.push('/'),
                    Some('n') => s.push('\n'),
                    Some('t') => s.push('\t'),
                    Some('r') => s.push('\r'),
                    Some('b') => s.push('\u{8}'),
                    Some('f') => s.push('\u{c}'),
                    Some('u') => {
                        let mut code = 0u32;
                        for _ in 0..4 {
                            let c = self
                                .bump()
                                .ok_or_else(|| ParseError("bad unicode escape".into()))?;
                            code = code * 16
                                + c.to_digit(16)
                                    .ok_or_else(|| ParseError("bad unicode escape".into()))?;
                        }
                        s.push(char::from_u32(code).unwrap_or('\u{fffd}'));
                    }
                    other => return Err(ParseError(format!("bad escape {:?}", other))),
                },
                Some(c) => s.push(c),
                None => return Err(ParseError("unterminated string".into())),
            }
        }
        Ok(s)
    }

    fn parse_number(&mut self) -> Result<Json, ParseError> {
        let start = self.pos;
        if self.peek() == Some('-') {
            self.bump();
        }
        while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
            self.bump();
        }
        if self.peek() == Some('.') {
            self.bump();
            while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                self.bump();
            }
        }
        if matches!(self.peek(), Some('e') | Some('E')) {
            self.bump();
            if matches!(self.peek(), Some('+') | Some('-')) {
                self.bump();
            }
            while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                self.bump();
            }
        }
        let text: String = self.chars[start..self.pos].iter().collect();
        text.parse::<f64>()
            .map(Json::Number)
            .map_err(|e| ParseError(format!("bad number '{}': {}", text, e)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_flat_object() {
        let j = parse(r#"{"values":[3.0,1.0,2.0]}"#).unwrap();
        assert_eq!(j.get("values").unwrap().as_array().unwrap().len(), 3);
        assert_eq!(
            j.get("values").unwrap().as_array().unwrap()[0].as_f64(),
            Some(3.0)
        );
    }

    #[test]
    fn parses_nested_objects_and_arrays() {
        let j = parse(
            r#"{"op":"call_service","service":"/plan_path","id":"call-17",
               "args":{"start":{"pose":{"position":{"x":-0.75,"y":2.25,"z":0.0}}}}}"#,
        )
        .unwrap();
        assert_eq!(j.get("service").unwrap().as_str(), Some("/plan_path"));
        let x = j
            .get("args")
            .unwrap()
            .get("start")
            .unwrap()
            .get("pose")
            .unwrap()
            .get("position")
            .unwrap()
            .get("x")
            .unwrap()
            .as_f64();
        assert_eq!(x, Some(-0.75));
    }

    #[test]
    fn whitespace_and_key_order_are_insignificant() {
        let a = parse(r#"{ "a" : 1 , "b" : 2 }"#).unwrap();
        let b = parse(r#"{"b":2,"a":1}"#).unwrap();
        assert_eq!(a.get("a").unwrap().as_f64(), b.get("a").unwrap().as_f64());
        assert_eq!(a.get("b").unwrap().as_f64(), b.get("b").unwrap().as_f64());
    }

    #[test]
    fn unknown_fields_are_preserved_but_ignorable() {
        let j = parse(r#"{"op":"publish","topic":"/x","msg":{},"extra_field":true}"#).unwrap();
        assert_eq!(j.get("op").unwrap().as_str(), Some("publish"));
        assert!(j.get("extra_field").is_some());
    }

    #[test]
    fn parses_booleans_and_null() {
        let j = parse(r#"{"result":true,"ok":false,"values":null}"#).unwrap();
        assert_eq!(j.get("result"), Some(&Json::Bool(true)));
        assert_eq!(j.get("ok"), Some(&Json::Bool(false)));
        assert_eq!(j.get("values"), Some(&Json::Null));
    }

    #[test]
    fn parses_negative_and_fractional_and_exponent_numbers() {
        assert_eq!(parse("-5.5").unwrap(), Json::Number(-5.5));
        assert_eq!(parse("0").unwrap(), Json::Number(0.0));
        assert_eq!(parse("1e3").unwrap(), Json::Number(1000.0));
        assert_eq!(parse("-2.5e-2").unwrap(), Json::Number(-0.025));
    }

    #[test]
    fn parses_escaped_strings() {
        let j = parse(r#"{"msg":"line\nbreak \"quoted\" back\\slash"}"#).unwrap();
        assert_eq!(
            j.get("msg").unwrap().as_str(),
            Some("line\nbreak \"quoted\" back\\slash")
        );
    }

    #[test]
    fn parses_unicode_escape() {
        let j = parse(r#"{"s":"Aé"}"#).unwrap();
        assert_eq!(j.get("s").unwrap().as_str(), Some("A\u{e9}"));
    }

    #[test]
    fn empty_array_and_object_round_trip() {
        assert_eq!(parse("[]").unwrap(), Json::Array(vec![]));
        assert_eq!(parse("{}").unwrap(), Json::Object(vec![]));
    }

    #[test]
    fn serialize_then_parse_is_identity_for_values() {
        let original = Json::obj(vec![
            (
                "heap",
                Json::Array(vec![
                    Json::Number(-1.0),
                    Json::Number(0.0),
                    Json::Number(3.5),
                ]),
            ),
            (
                "name",
                Json::String("a \"quoted\" \\ value\nwith newline".into()),
            ),
            ("flag", Json::Bool(true)),
            ("nothing", Json::Null),
        ]);
        let text = original.to_string();
        let reparsed = parse(&text).unwrap();
        assert_eq!(original, reparsed);
    }

    #[test]
    fn malformed_json_is_rejected_not_panicking() {
        assert!(parse("{").is_err());
        assert!(parse("{\"a\":}").is_err());
        assert!(parse("[1,2,").is_err());
        assert!(parse("not json at all").is_err());
        assert!(parse("").is_err());
        assert!(parse(r#"{"a":1"#).is_err());
    }

    #[test]
    fn get_on_non_object_returns_none() {
        assert_eq!(Json::Array(vec![]).get("x"), None);
        assert_eq!(Json::Number(1.0).get("x"), None);
        assert_eq!(Json::Null.get("x"), None);
    }
}
