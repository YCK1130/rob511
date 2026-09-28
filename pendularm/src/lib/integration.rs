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
///
/// This is a thin single-DOF wrapper around [`step_n`], so the checkpoint
/// service and the (possibly coupled, multi-joint) live arm always take the
/// same four substage computations.
pub fn step<F>(method: Integrator, time: f64, state: State, dt: f64, acceleration: F) -> State
where
    F: Fn(f64, f64, f64) -> f64,
{
    step_n(method, time, std::slice::from_ref(&state), dt, |t, states| {
        vec![acceleration(t, states[0].position, states[0].velocity)]
    })[0]
}

/// Advances a vector of coupled second-order states,
/// `qddot = acceleration(t, q, qdot)`, by one positive timestep. `state` and
/// the vector `acceleration` returns must have the same length.
///
/// Every substage combines all DOFs together before the next acceleration
/// evaluation, so joint coupling (a non-diagonal mass matrix) is preserved
/// exactly as it would be for a single DOF.
pub fn step_n<F>(method: Integrator, time: f64, state: &[State], dt: f64, acceleration: F) -> Vec<State>
where
    F: Fn(f64, &[State]) -> Vec<f64>,
{
    let combine = |base: &[State], velocity_scale: f64, accel: &[f64], accel_scale: f64| -> Vec<State> {
        base.iter()
            .zip(accel)
            .map(|(s, a)| State {
                position: s.position + s.velocity * velocity_scale,
                velocity: s.velocity + a * accel_scale,
            })
            .collect()
    };
    match method {
        Integrator::Euler => {
            let a = acceleration(time, state);
            combine(state, dt, &a, dt)
        }
        Integrator::Midpoint => {
            let a0 = acceleration(time, state);
            let mid = combine(state, dt * 0.5, &a0, dt * 0.5);
            let amid = acceleration(time + dt * 0.5, &mid);
            // The full step uses the midpoint's velocity *and* acceleration.
            state
                .iter()
                .zip(mid.iter().zip(&amid))
                .map(|(s, (m, a))| State { position: s.position + m.velocity * dt, velocity: s.velocity + a * dt })
                .collect()
        }
        Integrator::Verlet => {
            let a0 = acceleration(time, state);
            let predicted: Vec<State> = state
                .iter()
                .zip(&a0)
                .map(|(s, a)| State {
                    position: s.position + s.velocity * dt + 0.5 * a * dt * dt,
                    velocity: s.velocity + a * dt,
                })
                .collect();
            let a1 = acceleration(time + dt, &predicted);
            state
                .iter()
                .zip(a0.iter().zip(&a1))
                .zip(&predicted)
                .map(|((s, (a0, a1)), p)| State {
                    position: p.position,
                    velocity: s.velocity + 0.5 * (a0 + a1) * dt,
                })
                .collect()
        }
        Integrator::Rk4 => {
            let a1 = acceleration(time, state);
            let s2 = combine(state, dt * 0.5, &a1, dt * 0.5);
            let a2 = acceleration(time + dt * 0.5, &s2);
            let s3 = combine(state, dt * 0.5, &a2, dt * 0.5);
            let a3 = acceleration(time + dt * 0.5, &s3);
            let s4 = combine(state, dt, &a3, dt);
            let a4 = acceleration(time + dt, &s4);
            state
                .iter()
                .enumerate()
                .map(|(i, s)| State {
                    position: s.position
                        + dt * (s.velocity + 2.0 * s2[i].velocity + 2.0 * s3[i].velocity + s4[i].velocity) / 6.0,
                    velocity: s.velocity + dt * (a1[i] + 2.0 * a2[i] + 2.0 * a3[i] + a4[i]) / 6.0,
                })
                .collect()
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
        let mut left = self.parse_power()?;
        loop {
            let op = if self.consume('*') { '*' } else if self.consume('/') { '/' } else { break };
            left = Expr::Binary { op, left: Box::new(left), right: Box::new(self.parse_power()?) };
        }
        Ok(left)
    }

    // ^ is right-associative: `2^3^2` is `2^(3^2)`.
    fn parse_power(&mut self) -> Result<Expr, String> {
        let left = self.parse_unary()?;
        if self.consume('^') {
            Ok(Expr::Binary { op: '^', left: Box::new(left), right: Box::new(self.parse_power()?) })
        } else { Ok(left) }
    }

    // The spec ranks unary minus *above* `^` (just below atoms), so `-t^2`
    // is `(-t)^2`, and `2^-t` still parses because `^`'s operand is unary.
    fn parse_unary(&mut self) -> Result<Expr, String> {
        if self.consume('-') { Ok(Expr::UnaryMinus(Box::new(self.parse_unary()?))) } else { self.parse_atom() }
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

    fn eval(input: &str, t: f64) -> f64 {
        Expression::parse(input).unwrap_or_else(|e| panic!("{input:?}: {e}")).evaluate(t)
    }

    fn run(method: Integrator, f: impl Fn(f64) -> f64, dt: f64, steps: usize) -> State {
        let mut state = State { position: 0.0, velocity: 0.0 };
        for k in 0..steps {
            state = step(method, k as f64 * dt, state, dt, |t, _, _| f(t));
        }
        state
    }

    #[test]
    fn parser_follows_the_specified_precedence_and_associativity() {
        let cases = [
            ("t^2 + 3*t - 1", 2.0, 9.0),
            ("-t + 1", 2.0, -1.0),
            ("-t^2", 2.0, 4.0), // unary minus binds tighter than ^
            ("2^3^2", 0.0, 512.0),
            ("2^-1", 0.0, 0.5),
            ("10 - 4 - 3", 0.0, 3.0),
            ("16 / 4 / 2", 0.0, 2.0),
            ("2 + 3 * 4", 0.0, 14.0),
            ("2 * 3 ^ 2", 0.0, 18.0),
            ("(2 + 3) * -(4)", 0.0, -20.0),
            ("--t", 3.0, 3.0),
            (" 1.5e1 + .5 ", 0.0, 15.5),
            ("sin(t)^2 + cos(t)^2", 0.7, 1.0),
            ("tan(0) + exp(0) + sqrt(9) + ln(exp(2)) + abs(-4)", 0.0, 10.0),
        ];
        for (input, t, expected) in cases {
            assert!((eval(input, t) - expected).abs() < 1e-12, "{input:?} at t={t} gave {}", eval(input, t));
        }
        assert!(eval("sqrt(t)", -1.0).is_nan(), "domain errors are allowed to produce NaN");
    }

    #[test]
    fn parser_rejects_malformed_expressions() {
        for input in ["", "   ", "(", "(t", "t)", "()", "sin(t", "sin t", "sin", "x", "foo(t)", "1 2", "t t", "2t", "t +", "* t", "t ^", "t $ 1", "1e", "t,1"] {
            assert!(Expression::parse(input).is_err(), "{input:?} unexpectedly parsed");
        }
    }

    #[test]
    fn every_substage_is_evaluated_at_its_own_time() {
        // f = 1 (x = t^2/2): all but Euler are exact in one step. A midpoint
        // that advances position with the start velocity lands at 0, not 0.5.
        let constant = |_: f64| 1.0;
        let expected = [(Integrator::Euler, 0.0), (Integrator::Midpoint, 0.5), (Integrator::Verlet, 0.5), (Integrator::Rk4, 0.5)];
        for (method, position) in expected {
            let state = run(method, constant, 1.0, 1);
            assert!((state.position - position).abs() < 1e-12 && (state.velocity - 1.0).abs() < 1e-12, "{method:?}: {state:?}");
        }
        // f = t: a frozen-time implementation sees zero acceleration all step.
        let ramp = |t: f64| t;
        assert!((run(Integrator::Midpoint, ramp, 1.0, 1).velocity - 0.5).abs() < 1e-12);
        assert!((run(Integrator::Verlet, ramp, 1.0, 1).velocity - 0.5).abs() < 1e-12);
        let rk4 = run(Integrator::Rk4, ramp, 1.0, 1);
        assert!((rk4.position - 1.0 / 6.0).abs() < 1e-12 && (rk4.velocity - 0.5).abs() < 1e-12);
    }

    #[test]
    fn higher_order_methods_beat_euler_against_closed_forms() {
        // f = t -> x = t^3/6; f = sin(t) -> x = t - sin(t).
        let cases: [(fn(f64) -> f64, fn(f64) -> f64); 2] = [(|t| t, |t| t.powi(3) / 6.0), (|t| t.sin(), |t| t - t.sin())];
        for (f, exact) in cases {
            let error = |method| (run(method, f, 0.1, 20).position - exact(2.0)).abs();
            let (euler, midpoint, verlet, rk4) = (error(Integrator::Euler), error(Integrator::Midpoint), error(Integrator::Verlet), error(Integrator::Rk4));
            assert!(midpoint < euler / 10.0 && verlet < euler / 10.0, "euler {euler}, midpoint {midpoint}, verlet {verlet}");
            assert!(rk4 < 1e-6 && rk4 < midpoint, "rk4 {rk4}");
        }
    }
}
