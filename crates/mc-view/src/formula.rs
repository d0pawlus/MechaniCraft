//! Arithmetic formulas over plot channels, such as `hypot(x3', y3')`.

use thiserror::Error;

/// Deepest nesting of parentheses, calls and signs.
const MAX_DEPTH: usize = 100;

/// Errors in the text of a formula.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum FormulaError {
    #[error("formula is empty")]
    Empty,
    #[error("unexpected \"{0}\"")]
    Unexpected(String),
    #[error("formula ends too early")]
    Unfinished,
    #[error("\"{0}\" is not a number")]
    BadNumber(String),
    #[error("unknown function {0}")]
    UnknownFunction(String),
    #[error("{name} needs {needed} values, not {found}")]
    WrongCount {
        name: String,
        needed: usize,
        found: usize,
    },
    #[error("unknown name {0}")]
    UnknownName(String),
    #[error("formula is nested too deeply")]
    TooDeep,
}

#[derive(Debug, Clone, Copy)]
enum Function {
    Of1(fn(f64) -> f64),
    Of2(fn(f64, f64) -> f64),
    SegmentDistance,
}

const FUNCTIONS: [(&str, Function); 21] = {
    use Function::{Of1, Of2, SegmentDistance};
    [
        ("sin", Of1(f64::sin)),
        ("cos", Of1(f64::cos)),
        ("tan", Of1(f64::tan)),
        ("asin", Of1(f64::asin)),
        ("acos", Of1(f64::acos)),
        ("atan", Of1(f64::atan)),
        ("sqrt", Of1(f64::sqrt)),
        ("abs", Of1(f64::abs)),
        ("exp", Of1(f64::exp)),
        ("ln", Of1(f64::ln)),
        ("log10", Of1(f64::log10)),
        ("sign", Of1(sign)),
        ("deg", Of1(f64::to_degrees)),
        ("rad", Of1(f64::to_radians)),
        ("atan2", Of2(f64::atan2)),
        ("min", Of2(smaller)),
        ("max", Of2(larger)),
        ("hypot", Of2(f64::hypot)),
        ("pow", Of2(f64::powf)),
        ("mod", Of2(f64::rem_euclid)),
        ("segdist", SegmentDistance),
    ]
};

impl Function {
    fn count(self) -> usize {
        match self {
            Self::Of1(_) => 1,
            Self::Of2(_) => 2,
            Self::SegmentDistance => 6,
        }
    }
}

fn sign(v: f64) -> f64 {
    if v == 0.0 { 0.0 } else { v.signum() }
}

/// Unlike `f64::min`, passes an undefined value on.
fn smaller(a: f64, b: f64) -> f64 {
    if a.is_nan() || a < b { a } else { b }
}

fn larger(a: f64, b: f64) -> f64 {
    if a.is_nan() || a > b { a } else { b }
}

/// Distance of point `p` from the segment between `a` and `b`.
pub fn segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let e = [p[0] - a[0], p[1] - a[1]];
    let length2 = d[0] * d[0] + d[1] * d[1];
    let s = if length2 > 0.0 {
        ((e[0] * d[0] + e[1] * d[1]) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (e[0] - s * d[0]).hypot(e[1] - s * d[1])
}

/// One operation of a stack machine.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Op {
    Number(f64),
    /// Value of the name with this index.
    Name(usize),
    Negate,
    Add,
    Subtract,
    Multiply,
    Divide,
    Power,
    /// Function with this index in [`FUNCTIONS`].
    Call(usize),
}

/// A parsed formula.
#[derive(Debug, Clone, PartialEq)]
pub struct Formula {
    ops: Vec<Op>,
    names: Vec<String>,
}

impl Formula {
    pub fn parse(text: &str) -> Result<Self, FormulaError> {
        let tokens = tokens(text)?;
        if tokens.is_empty() {
            return Err(FormulaError::Empty);
        }
        let mut parser = Parser {
            tokens: &tokens,
            at: 0,
            depth: 0,
            out: Self {
                ops: Vec::new(),
                names: Vec::new(),
            },
        };
        parser.sum()?;
        match parser.peek() {
            Some(t) => Err(t.unexpected()),
            None => Ok(parser.out),
        }
    }

    /// Names used, in the order in which [`Formula::eval`] takes their values.
    pub fn names(&self) -> &[String] {
        &self.names
    }

    /// Value for the given values of [`Formula::names`]; NaN when undefined.
    pub fn eval(&self, values: &[f64]) -> f64 {
        let mut stack: Vec<f64> = Vec::with_capacity(self.ops.len());
        for op in &self.ops {
            let mut pop = || stack.pop().unwrap_or(f64::NAN);
            // The second operand is on top of the first.
            let mut binary = |f: fn(f64, f64) -> f64| {
                let b = pop();
                f(pop(), b)
            };
            let v = match *op {
                Op::Number(v) => v,
                Op::Name(i) => values.get(i).copied().unwrap_or(f64::NAN),
                Op::Negate => -pop(),
                Op::Add => binary(|a, b| a + b),
                Op::Subtract => binary(|a, b| a - b),
                Op::Multiply => binary(|a, b| a * b),
                Op::Divide => binary(|a, b| a / b),
                Op::Power => binary(f64::powf),
                Op::Call(i) => match FUNCTIONS[i].1 {
                    Function::Of1(f) => f(pop()),
                    Function::Of2(f) => binary(f),
                    Function::SegmentDistance => {
                        let [by, bx, ay, ax, py, px] = std::array::from_fn(|_| pop());
                        segment_distance([px, py], [ax, ay], [bx, by])
                    }
                },
            };
            stack.push(v);
        }
        stack.pop().unwrap_or(f64::NAN)
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Number(f64),
    Name(String),
    Symbol(char),
}

impl Token {
    fn unexpected(&self) -> FormulaError {
        FormulaError::Unexpected(match self {
            Self::Number(v) => v.to_string(),
            Self::Name(name) => name.clone(),
            Self::Symbol(c) => c.to_string(),
        })
    }
}

fn tokens(text: &str) -> Result<Vec<Token>, FormulaError> {
    let mut out = Vec::new();
    let mut rest = text.trim_start();
    while let Some(c) = rest.chars().next() {
        let length = if c.is_ascii_digit() || c == '.' {
            number_length(rest)
        } else if c.is_ascii_alphabetic() {
            let name = rest.find(|c: char| !c.is_ascii_alphanumeric() && c != '_');
            let name = name.unwrap_or(rest.len());
            // Primes mark derivatives: x3', x3''.
            let primes = rest[name..].bytes().take_while(|&b| b == b'\'').count();
            name + primes
        } else {
            c.len_utf8()
        };
        let (word, after) = rest.split_at(length);
        out.push(if c.is_ascii_digit() || c == '.' {
            let number = word.parse();
            Token::Number(number.map_err(|_| FormulaError::BadNumber(word.to_owned()))?)
        } else if c.is_ascii_alphabetic() {
            Token::Name(word.to_owned())
        } else {
            Token::Symbol(c)
        });
        rest = after.trim_start();
    }
    Ok(out)
}

/// Bytes of the number that `text` starts with, exponent included.
fn number_length(text: &str) -> usize {
    let bytes = text.as_bytes();
    let digits = |from: usize| {
        let part = &bytes[from..];
        from + part.iter().take_while(|b| b.is_ascii_digit()).count()
    };
    let mut end = digits(0);
    if bytes.get(end) == Some(&b'.') {
        end = digits(end + 1);
    }
    if matches!(bytes.get(end), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(bytes.get(end + 1), Some(b'+' | b'-')));
        let exponent = digits(end + 1 + sign);
        if exponent > end + 1 + sign {
            end = exponent;
        }
    }
    end
}

struct Parser<'a> {
    tokens: &'a [Token],
    at: usize,
    depth: usize,
    out: Formula,
}

impl Parser<'_> {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.at)
    }

    fn accept(&mut self, symbol: char) -> bool {
        let found = self.peek() == Some(&Token::Symbol(symbol));
        self.at += usize::from(found);
        found
    }

    fn expect(&mut self, symbol: char) -> Result<(), FormulaError> {
        if self.accept(symbol) {
            return Ok(());
        }
        Err(self
            .peek()
            .map_or(FormulaError::Unfinished, Token::unexpected))
    }

    fn sum(&mut self) -> Result<(), FormulaError> {
        self.product()?;
        loop {
            let op = if self.accept('+') {
                Op::Add
            } else if self.accept('-') {
                Op::Subtract
            } else {
                return Ok(());
            };
            self.product()?;
            self.out.ops.push(op);
        }
    }

    fn product(&mut self) -> Result<(), FormulaError> {
        self.signed()?;
        loop {
            let op = if self.accept('*') {
                Op::Multiply
            } else if self.accept('/') {
                Op::Divide
            } else {
                return Ok(());
            };
            self.signed()?;
            self.out.ops.push(op);
        }
    }

    /// A power with signs in front, which bind weaker: `-x^2` is `-(x^2)`.
    /// All nesting passes through here.
    fn signed(&mut self) -> Result<(), FormulaError> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err(FormulaError::TooDeep);
        }
        if self.accept('-') {
            self.signed()?;
            self.out.ops.push(Op::Negate);
        } else if self.accept('+') {
            self.signed()?;
        } else {
            self.value()?;
            if self.accept('^') {
                self.signed()?;
                self.out.ops.push(Op::Power);
            }
        }
        self.depth -= 1;
        Ok(())
    }

    fn value(&mut self) -> Result<(), FormulaError> {
        let token = self.peek().cloned().ok_or(FormulaError::Unfinished)?;
        self.at += 1;
        match token {
            Token::Number(v) => self.out.ops.push(Op::Number(v)),
            Token::Symbol('(') => {
                self.sum()?;
                self.expect(')')?;
            }
            Token::Symbol(_) => return Err(token.unexpected()),
            Token::Name(name) if self.accept('(') => self.call(&name)?,
            Token::Name(name) if name == "pi" => {
                self.out.ops.push(Op::Number(std::f64::consts::PI));
            }
            Token::Name(name) => {
                let known = self.out.names.iter().position(|n| *n == name);
                let index = known.unwrap_or_else(|| {
                    self.out.names.push(name);
                    self.out.names.len() - 1
                });
                self.out.ops.push(Op::Name(index));
            }
        }
        Ok(())
    }

    /// Values and closing parenthesis of a call.
    fn call(&mut self, name: &str) -> Result<(), FormulaError> {
        let function = FUNCTIONS.iter().position(|f| f.0 == name);
        let function = function.ok_or_else(|| FormulaError::UnknownFunction(name.to_owned()))?;
        let mut found = 0;
        while found == 0 || self.accept(',') {
            self.sum()?;
            found += 1;
        }
        self.expect(')')?;
        let needed = FUNCTIONS[function].1.count();
        if found != needed {
            return Err(FormulaError::WrongCount {
                name: name.to_owned(),
                needed,
                found,
            });
        }
        self.out.ops.push(Op::Call(function));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn value(text: &str) -> f64 {
        Formula::parse(text).unwrap().eval(&[])
    }

    #[test]
    fn operators_bind_as_in_mathematics() {
        for (text, expected) in [
            ("1 + 2*3", 7.0),
            ("(1 + 2)*3", 9.0),
            ("7 - 2 - 1", 4.0),
            ("8/4/2", 1.0),
            ("-3^2", -9.0),
            ("2^-1", 0.5),
            ("2^3^2", 512.0),
            ("2*-3", -6.0),
            ("2E3 + .5", 2000.5),
            ("1.5e-1", 0.15),
            ("max(1, min(5, 3))", 3.0),
            ("deg(atan2(1, 0))", 90.0),
            ("segdist(0, 2, -1, 0, 1, 0)", 2.0),
            ("segdist(4, 4, -1, 0, 1, 0)", 5.0),
            ("sign(0) + cos(pi)", -1.0),
        ] {
            assert!((value(text) - expected).abs() < 1e-12, "{text}");
        }
        assert!(value("sqrt(-1)").is_nan());
        assert!(value("max(sqrt(-1), 1)").is_nan(), "undefined is passed on");
    }

    #[test]
    fn names_are_channel_labels() {
        let f = Formula::parse("x3'' * E7 - x3 + t*x3''").unwrap();
        assert_eq!(f.names(), ["x3''", "E7", "x3", "t"]);
        assert_eq!(f.eval(&[2.0, 5.0, 1.0, 3.0]), 15.0);
        assert_eq!(Formula::parse("2*E7").unwrap().names(), ["E7"]);
    }

    #[test]
    fn mistakes_are_named() {
        use FormulaError as E;
        for (text, error) in [
            ("  ", E::Empty),
            ("1 +", E::Unfinished),
            ("(1", E::Unfinished),
            ("1)", E::Unexpected(")".into())),
            ("2x3", E::Unexpected("x3".into())),
            ("x3 $", E::Unexpected("$".into())),
            ("1.2.3", E::Unexpected("0.3".into())),
            (".", E::BadNumber(".".into())),
            ("foo(1)", E::UnknownFunction("foo".into())),
        ] {
            assert_eq!(Formula::parse(text), Err(error), "{text}");
        }
        let count = Formula::parse("hypot(1)").unwrap_err();
        assert_eq!(count.to_string(), "hypot needs 2 values, not 1");
        for deep in [
            "(".repeat(100_000),
            "-".repeat(100_000),
            "2^".repeat(100_000),
        ] {
            assert_eq!(Formula::parse(&deep), Err(E::TooDeep));
        }
    }
}
