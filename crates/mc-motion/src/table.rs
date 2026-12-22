//! Motions given as samples, e.g. measured or computed by another program.

use crate::CurveError;
use crate::spline::{check_rows, interval};

/// Longest motion file that is accepted.
pub const MAX_ROWS: usize = 10_000;

/// Samples `[t, u, v, a]` of a motion.
///
/// Between samples the position is a polynomial of degree 5 that meets the
/// position, velocity and acceleration of both, so `v` and `a` are always the
/// derivatives of `u`.
#[derive(Debug, Clone, PartialEq)]
pub struct MotionTable {
    rows: Vec<[f64; 4]>,
}

impl MotionTable {
    /// Table from rows `[t, u, v, a]` with increasing `t`.
    pub fn new(rows: Vec<[f64; 4]>) -> Result<Self, CurveError> {
        check_rows(&rows)?;
        if rows.len() > MAX_ROWS {
            return Err(CurveError::TooManyRows);
        }
        let table = Self { rows };
        // Very short intervals or huge values can overflow.
        let finite = table.rows.windows(2).all(|w| {
            let (u, v, a) = table.eval(0.5 * (w[0][0] + w[1][0]));
            u.is_finite() && v.is_finite() && a.is_finite()
        });
        if finite {
            Ok(table)
        } else {
            Err(CurveError::OutOfRange)
        }
    }

    pub fn rows(&self) -> &[[f64; 4]] {
        &self.rows
    }

    /// First and last time.
    pub fn range(&self) -> (f64, f64) {
        // `new` guarantees at least two rows.
        (self.rows[0][0], self.rows[self.rows.len() - 1][0])
    }

    /// Returns `(u, v, a)` at time `t` within [`MotionTable::range`].
    pub fn eval(&self, t: f64) -> (f64, f64, f64) {
        let i = interval(&self.rows, t);
        let [t0, u0, v0, a0] = self.rows[i];
        let [t1, u1, v1, a1] = self.rows[i + 1];
        let h = t1 - t0;
        // In the local variable s = (t - t0) / h, 0..=1.
        let s = (t - t0) / h;
        let (v0, v1) = (v0 * h, v1 * h);
        let (a0, a1) = (a0 * h * h, a1 * h * h);
        // What the first three terms miss at the end of the interval.
        let d = u1 - u0 - v0 - 0.5 * a0;
        let dv = v1 - v0 - a0;
        let da = a1 - a0;
        let c3 = 10.0 * d - 4.0 * dv + 0.5 * da;
        let c4 = -15.0 * d + 7.0 * dv - da;
        let c5 = 6.0 * d - 3.0 * dv + 0.5 * da;
        let u = u0 + s * (v0 + s * (0.5 * a0 + s * (c3 + s * (c4 + s * c5))));
        let v = v0 + s * (a0 + s * (3.0 * c3 + s * (4.0 * c4 + s * 5.0 * c5)));
        let a = a0 + s * (6.0 * c3 + s * (12.0 * c4 + s * 20.0 * c5));
        (u, v / h, a / (h * h))
    }
}

/// Contents of a motion file.
#[derive(Debug, Clone, PartialEq)]
pub enum MotionFile {
    /// Two columns: time and position.
    Positions(Vec<[f64; 2]>),
    /// Four columns: time, position, velocity and acceleration.
    Full(Vec<[f64; 4]>),
}

/// Reads a text file with the columns `t u` or `t u v a` in SI units.
///
/// Columns are separated by spaces, tabs, commas or semicolons. Empty lines
/// and lines starting with `#` or `%` are skipped, and so are heading lines
/// before the first row of numbers.
pub fn parse_motion_file(text: &str) -> Result<MotionFile, CurveError> {
    let mut rows: Vec<Vec<f64>> = Vec::new();
    for (i, line) in text.trim_start_matches('\u{feff}').lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with(['#', '%']) {
            continue;
        }
        // "0,5 1,5" is two numbers with decimal commas, not four.
        let tight_comma = line
            .split(',')
            .skip(1)
            .any(|s| !s.starts_with(char::is_whitespace));
        let other = line.contains(|c: char| c.is_whitespace() || c == ';');
        if tight_comma && other {
            return Err(CurveError::BadLine { line: i + 1 });
        }
        let numbers: Result<Vec<f64>, _> = line
            .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
            .filter(|s| !s.is_empty())
            .map(str::parse)
            .collect();
        match numbers {
            Ok(row)
                if matches!(row.len(), 2 | 4)
                    && rows.first().is_none_or(|r| r.len() == row.len()) =>
            {
                rows.push(row);
            }
            // A heading such as "time position".
            Err(_) if rows.is_empty() && !line.starts_with(|c: char| c.is_ascii_digit()) => {}
            _ => return Err(CurveError::BadLine { line: i + 1 }),
        }
        if rows.len() > MAX_ROWS {
            return Err(CurveError::TooManyRows);
        }
    }
    let full = rows.first().is_some_and(|r| r.len() == 4);
    Ok(if full {
        let rows: Vec<[f64; 4]> = rows.iter().map(|r| [r[0], r[1], r[2], r[3]]).collect();
        check_rows(&rows)?;
        MotionFile::Full(rows)
    } else {
        let rows: Vec<[f64; 2]> = rows.iter().map(|r| [r[0], r[1]]).collect();
        check_rows(&rows)?;
        MotionFile::Positions(rows)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    /// Samples of u = sin(3t) + t.
    fn sine(n: u32) -> Vec<[f64; 4]> {
        (0..=n)
            .map(|i| {
                let t = 0.2 + f64::from(i) / f64::from(n);
                let (s, c) = (3.0 * t).sin_cos();
                [t, s + t, 3.0 * c + 1.0, -9.0 * s]
            })
            .collect()
    }

    #[test]
    fn follows_a_smooth_motion_between_samples() {
        let table = MotionTable::new(sine(20)).unwrap();
        for i in 0..=333 {
            let t = 0.2 + f64::from(i) / 333.0;
            let (u, v, a) = table.eval(t);
            assert_abs_diff_eq!(u, (3.0 * t).sin() + t, epsilon = 1e-9);
            assert_abs_diff_eq!(v, 3.0 * (3.0 * t).cos() + 1.0, epsilon = 1e-7);
            assert_abs_diff_eq!(a, -9.0 * (3.0 * t).sin(), epsilon = 1e-4);
        }
    }

    #[test]
    fn velocity_is_the_derivative_even_for_inconsistent_samples() {
        let table = MotionTable::new(vec![
            [0.0, 0.0, 5.0, 0.0],
            [0.4, 1.0, -3.0, 2.0],
            [1.0, 1.0, 0.0, 0.0],
        ])
        .unwrap();
        let h = 1e-6;
        for i in 1..50 {
            let t = f64::from(i) / 50.0 + 1e-3;
            let (u0, v0, _) = table.eval(t - h);
            let (_, v, a) = table.eval(t);
            let (u1, v1, _) = table.eval(t + h);
            assert_abs_diff_eq!((u1 - u0) / (2.0 * h), v, epsilon = 1e-5);
            assert_abs_diff_eq!((v1 - v0) / (2.0 * h), a, epsilon = 1e-3);
        }
    }

    #[test]
    fn file_with_headings_comments_and_mixed_separators() {
        let text = "\u{feff}# made by hand\nt u v a\n0 0 0 0\n\n0.5; 1; 2, 0\r\n1\t2 0 -1e0\n";
        assert_eq!(
            parse_motion_file(text).unwrap(),
            MotionFile::Full(vec![
                [0.0, 0.0, 0.0, 0.0],
                [0.5, 1.0, 2.0, 0.0],
                [1.0, 2.0, 0.0, -1.0]
            ])
        );
        assert_eq!(
            parse_motion_file("0 1\n1 2").unwrap(),
            MotionFile::Positions(vec![[0.0, 1.0], [1.0, 2.0]])
        );
    }

    #[test]
    fn unusable_files_name_the_line_or_row() {
        let err = |t: &str| parse_motion_file(t).unwrap_err();
        assert_eq!(err(""), CurveError::TooFewRows);
        assert_eq!(err("heading only"), CurveError::TooFewRows);
        assert_eq!(err("0 0\n1 x"), CurveError::BadLine { line: 2 });
        assert_eq!(err("0 0\n1 2 3 4"), CurveError::BadLine { line: 2 });
        assert_eq!(err("0 0 0\n1 2 3"), CurveError::BadLine { line: 1 });
        // Decimal commas must not pass for separators.
        assert_eq!(err("0,5 1,5\n"), CurveError::BadLine { line: 1 });
        assert_eq!(err("0,5;1,5\n"), CurveError::BadLine { line: 1 });
        assert_eq!(err("0 0\n0 1"), CurveError::BadRow { row: 2 });
        assert_eq!(err("0 0\nnan 1"), CurveError::BadRow { row: 2 });
        let long = (0..=MAX_ROWS)
            .map(|i| format!("{i} 0\n"))
            .collect::<String>();
        assert_eq!(err(&long), CurveError::TooManyRows);
    }
}
