//! Pure numerical-integration primitives shared by the checkpoint service and
//! the live arm simulator.  Keeping this module free of JSON and sockets makes
//! its numerical behavior straightforward to test and reuse.

/// The four methods exposed by the Project 2 service contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Integrator {
    Euler,
    Midpoint,
    Verlet,
    Rk4,
}

impl Integrator {
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "euler" => Some(Self::Euler),
            "midpoint" => Some(Self::Midpoint),
            "verlet" => Some(Self::Verlet),
            "rk4" => Some(Self::Rk4),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Euler => "euler",
            Self::Midpoint => "midpoint",
            Self::Verlet => "verlet",
            Self::Rk4 => "rk4",
        }
    }
}

/// Position and velocity of a second-order system at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State {
    pub position: f64,
    pub velocity: f64,
}

/// Advances `qddot = acceleration(t, q, qdot)` by one positive timestep.
pub fn step<F>(method: Integrator, time: f64, state: State, dt: f64, acceleration: F) -> State
where
    F: Fn(f64, f64, f64) -> f64,
{
    match method {
        Integrator::Euler => {
            let a = acceleration(time, state.position, state.velocity);
            State {
                position: state.position + state.velocity * dt,
                velocity: state.velocity + a * dt,
            }
        }
        Integrator::Midpoint => {
            let a0 = acceleration(time, state.position, state.velocity);
            let mid = State {
                position: state.position + state.velocity * dt * 0.5,
                velocity: state.velocity + a0 * dt * 0.5,
            };
            let amid = acceleration(time + dt * 0.5, mid.position, mid.velocity);
            State {
                position: state.position + mid.velocity * dt,
                velocity: state.velocity + amid * dt,
            }
        }
        Integrator::Verlet => {
            let a0 = acceleration(time, state.position, state.velocity);
            let position = state.position + state.velocity * dt + 0.5 * a0 * dt * dt;
            let predicted_velocity = state.velocity + a0 * dt;
            let a1 = acceleration(time + dt, position, predicted_velocity);
            State {
                position,
                velocity: state.velocity + 0.5 * (a0 + a1) * dt,
            }
        }
        Integrator::Rk4 => {
            // Treat (position, velocity) as a first-order two-vector.
            let a1 = acceleration(time, state.position, state.velocity);
            let p2 = state.position + state.velocity * dt * 0.5;
            let v2 = state.velocity + a1 * dt * 0.5;
            let a2 = acceleration(time + dt * 0.5, p2, v2);
            let p3 = state.position + v2 * dt * 0.5;
            let v3 = state.velocity + a2 * dt * 0.5;
            let a3 = acceleration(time + dt * 0.5, p3, v3);
            let p4 = state.position + v3 * dt;
            let v4 = state.velocity + a3 * dt;
            let a4 = acceleration(time + dt, p4, v4);
            State {
                position: state.position + dt * (state.velocity + 2.0 * v2 + 2.0 * v3 + v4) / 6.0,
                velocity: state.velocity + dt * (a1 + 2.0 * a2 + 2.0 * a3 + a4) / 6.0,
            }
        }
    }
}

/// A parsed math expression whose sole variable is `t`.
#[derive(Debug, Clone)]
pub struct Expression(Expr);

impl Expression {
    pub fn parse(input: &str) -> Result<Self, String> {
        let mut parser = ExpressionParser::new(input);
        let expression = parser.parse_sum()?;
        parser.skip_space();
        if parser.peek().is_some() {
            return Err(format!("unexpected trailing input at character {}", parser.position));
        }
        Ok(Self(expression))
    }

    pub fn evaluate(&self, time: f64) -> f64 {
        self.0.evaluate(time)
    }
}

#[derive(Debug, Clone)]
enum Expr {
    Number(f64),
    Time,
    UnaryMinus(Box<Expr>),
    Binary { op: char, left: Box<Expr>, right: Box<Expr> },
    Function { name: Function, argument: Box<Expr> },
}

#[derive(Debug, Clone, Copy)]
enum Function { Sin, Cos, Tan, Exp, Sqrt, Ln, Abs }

impl Expr {
    fn evaluate(&self, time: f64) -> f64 {
        match self {
            Self::Number(value) => *value,
            Self::Time => time,
            Self::UnaryMinus(value) => -value.evaluate(time),
            Self::Binary { op, left, right } => match op {
                '+' => left.evaluate(time) + right.evaluate(time),
                '-' => left.evaluate(time) - right.evaluate(time),
                '*' => left.evaluate(time) * right.evaluate(time),
                '/' => left.evaluate(time) / right.evaluate(time),
                '^' => left.evaluate(time).powf(right.evaluate(time)),
                _ => unreachable!("parser only constructs known binary operators"),
            },
            Self::Function { name, argument } => match name {
                Function::Sin => argument.evaluate(time).sin(),
                Function::Cos => argument.evaluate(time).cos(),
                Function::Tan => argument.evaluate(time).tan(),
                Function::Exp => argument.evaluate(time).exp(),
                Function::Sqrt => argument.evaluate(time).sqrt(),
                Function::Ln => argument.evaluate(time).ln(),
                Function::Abs => argument.evaluate(time).abs(),
            },
        }
    }
}

struct ExpressionParser {
    chars: Vec<char>,
    position: usize,
}

impl ExpressionParser {
    fn new(input: &str) -> Self { Self { chars: input.chars().collect(), position: 0 } }
    fn peek(&self) -> Option<char> { self.chars.get(self.position).copied() }
    fn skip_space(&mut self) { while self.peek().is_some_and(char::is_whitespace) { self.position += 1; } }
    fn consume(&mut self, expected: char) -> bool {
        self.skip_space();
        if self.peek() == Some(expected) { self.position += 1; true } else { false }
    }

    // + and - are left-associative and have the lowest precedence.
    fn parse_sum(&mut self) -> Result<Expr, String> {
        let mut left = self.parse_product()?;
        loop {
            let op = if self.consume('+') { '+' } else if self.consume('-') { '-' } else { break };
            left = Expr::Binary { op, left: Box::new(left), right: Box::new(self.parse_product()?) };
        }
        Ok(left)
    }

    // * and / are left-associative.
    fn parse_product(&mut self) -> Result<Expr, String> {
        let mut left = self.parse_unary()?;
        loop {
            let op = if self.consume('*') { '*' } else if self.consume('/') { '/' } else { break };
            left = Expr::Binary { op, left: Box::new(left), right: Box::new(self.parse_unary()?) };
        }
        Ok(left)
    }

    // ^ is right-associative. Its right side is unary, so `2^-2` works.
    fn parse_power(&mut self) -> Result<Expr, String> {
        let left = self.parse_atom()?;
        if self.consume('^') {
            Ok(Expr::Binary { op: '^', left: Box::new(left), right: Box::new(self.parse_unary()?) })
        } else { Ok(left) }
    }

    // Unary minus is lower precedence than exponentiation, so `-t^2` means
    // `-(t^2)`, while recursive parsing still permits `--t`.
    fn parse_unary(&mut self) -> Result<Expr, String> {
        if self.consume('-') { Ok(Expr::UnaryMinus(Box::new(self.parse_unary()?))) } else { self.parse_power() }
    }

    fn parse_atom(&mut self) -> Result<Expr, String> {
        self.skip_space();
        if self.consume('(') {
            let expression = self.parse_sum()?;
            if !self.consume(')') { return Err(format!("expected ')' at character {}", self.position)); }
            return Ok(expression);
        }
        if self.peek().is_some_and(|c| c.is_ascii_digit() || c == '.') { return self.parse_number(); }
        if self.peek().is_some_and(|c| c.is_ascii_alphabetic()) { return self.parse_identifier(); }
        Err(format!("expected expression at character {}", self.position))
    }

    fn parse_number(&mut self) -> Result<Expr, String> {
        let start = self.position;
        let mut has_digit = false;
        while self.peek().is_some_and(|c| c.is_ascii_digit()) { self.position += 1; has_digit = true; }
        if self.peek() == Some('.') {
            self.position += 1;
            while self.peek().is_some_and(|c| c.is_ascii_digit()) { self.position += 1; has_digit = true; }
        }
        if !has_digit { return Err(format!("invalid number at character {}", start)); }
        if matches!(self.peek(), Some('e') | Some('E')) {
            self.position += 1;
            if matches!(self.peek(), Some('+') | Some('-')) { self.position += 1; }
            let exponent_start = self.position;
            while self.peek().is_some_and(|c| c.is_ascii_digit()) { self.position += 1; }
            if self.position == exponent_start { return Err(format!("invalid exponent at character {}", start)); }
        }
        let text: String = self.chars[start..self.position].iter().collect();
        text.parse::<f64>().map(Expr::Number).map_err(|_| format!("invalid number '{}'", text))
    }

    fn parse_identifier(&mut self) -> Result<Expr, String> {
        let start = self.position;
        while self.peek().is_some_and(|c| c.is_ascii_alphabetic()) { self.position += 1; }
        let name: String = self.chars[start..self.position].iter().collect();
        if name == "t" { return Ok(Expr::Time); }
        let function = match name.as_str() {
            "sin" => Function::Sin, "cos" => Function::Cos, "tan" => Function::Tan,
            "exp" => Function::Exp, "sqrt" => Function::Sqrt, "ln" => Function::Ln, "abs" => Function::Abs,
            _ => return Err(format!("unknown identifier '{}'", name)),
        };
        if !self.consume('(') { return Err(format!("expected '(' after function '{}'", name)); }
        let argument = self.parse_sum()?;
        if !self.consume(')') { return Err(format!("expected ')' after function '{}'", name)); }
        Ok(Expr::Function { name: function, argument: Box::new(argument) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(actual: f64, expected: f64, tolerance: f64) {
        assert!((actual - expected).abs() <= tolerance, "expected {expected}, got {actual}");
    }

    #[test]
    fn parser_honors_precedence_associativity_and_functions() {
        near(Expression::parse("-t^2 + 3*t - 1").unwrap().evaluate(2.0), 1.0, 1e-12);
        near(Expression::parse("2^3^2").unwrap().evaluate(0.0), 512.0, 1e-12);
        near(Expression::parse("sin(t) + sqrt(4) + abs(-3) + ln(exp(1))").unwrap().evaluate(0.0), 6.0, 1e-12);
    }

    #[test]
    fn parser_rejects_malformed_input() {
        for input in ["", "()", "sin(t", "wat(t)", "1 2", "t!", "sin t", "1e"] {
            assert!(Expression::parse(input).is_err(), "{input:?} unexpectedly parsed");
        }
    }

    #[test]
    fn solvers_evaluate_time_at_their_actual_substages() {
        let initial = State { position: 0.0, velocity: 0.0 };
        let acceleration = |time: f64, _: f64, _: f64| time;
        let midpoint = step(Integrator::Midpoint, 0.0, initial, 1.0, acceleration);
        let verlet = step(Integrator::Verlet, 0.0, initial, 1.0, acceleration);
        let rk4 = step(Integrator::Rk4, 0.0, initial, 1.0, acceleration);
        // The first midpoint stage sees zero acceleration at t=0, but the
        // second must see f(0.5)=0.5. A frozen-time implementation returns
        // zero velocity here.
        near(midpoint.velocity, 0.5, 1e-12);
        near(verlet.velocity, 0.5, 1e-12);
        near(rk4.position, 1.0 / 6.0, 1e-12);
    }

    #[test]
    fn rk4_is_more_accurate_than_euler_for_smooth_forcing() {
        let initial = State { position: 0.0, velocity: 0.0 };
        let acceleration = |time: f64, _: f64, _: f64| time;
        let euler = step(Integrator::Euler, 0.0, initial, 1.0, acceleration);
        let rk4 = step(Integrator::Rk4, 0.0, initial, 1.0, acceleration);
        assert!((rk4.position - 1.0 / 6.0).abs() < (euler.position - 1.0 / 6.0).abs());
    }
}
