//! Cubic interpolation with continuous second derivative.

use crate::CurveError;

/// Condition at both ends of a [`CubicSpline`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ends {
    /// Zero slope: a motion that starts and stops at rest.
    Rest,
    /// Zero curvature.
    Natural,
}

/// Cubic spline `y(x)` through given points, twice continuously
/// differentiable. Beyond its ends it continues as a straight line.
#[derive(Debug, Clone, PartialEq)]
pub struct CubicSpline {
    points: Vec<[f64; 2]>,
    /// Second derivative at every point.
    curvature: Vec<f64>,
}

impl CubicSpline {
    /// Spline through `points`, given as `[x, y]` with increasing `x`.
    pub fn new(points: Vec<[f64; 2]>, ends: Ends) -> Result<Self, CurveError> {
        check_rows(&points)?;
        let curvature = curvature(&points, ends);
        // Values that are finite but huge can overflow in the differences.
        if !curvature.iter().all(|m| m.is_finite()) {
            return Err(CurveError::OutOfRange);
        }
        Ok(Self { points, curvature })
    }

    pub fn points(&self) -> &[[f64; 2]] {
        &self.points
    }

    /// First and last `x`.
    pub fn range(&self) -> (f64, f64) {
        // `new` guarantees at least two points.
        (self.points[0][0], self.points[self.points.len() - 1][0])
    }

    /// Returns `(y, y', y'')` at `x`.
    pub fn eval(&self, x: f64) -> (f64, f64, f64) {
        let (first, last) = self.range();
        if x < first || x > last {
            let end = if x < first { first } else { last };
            let (y, slope, _) = self.eval(end);
            return (y + slope * (x - end), slope, 0.0);
        }
        let i = interval(&self.points, x);
        let ([x0, y0], [x1, y1]) = (self.points[i], self.points[i + 1]);
        let (m0, m1) = (self.curvature[i], self.curvature[i + 1]);
        let h = x1 - x0;
        let (a, b) = ((x1 - x) / h, (x - x0) / h);
        let h26 = h * h / 6.0;
        (
            a * y0 + b * y1 + ((a * a * a - a) * m0 + (b * b * b - b) * m1) * h26,
            (y1 - y0) / h + ((1.0 - 3.0 * a * a) * m0 + (3.0 * b * b - 1.0) * m1) * h / 6.0,
            a * m0 + b * m1,
        )
    }
}

/// Checks that there are at least two rows, all finite, with an increasing
/// first column.
pub(crate) fn check_rows<const N: usize>(rows: &[[f64; N]]) -> Result<(), CurveError> {
    if rows.len() < 2 {
        return Err(CurveError::TooFewRows);
    }
    for (i, row) in rows.iter().enumerate() {
        if !row.iter().all(|v| v.is_finite()) || (i > 0 && row[0] <= rows[i - 1][0]) {
            return Err(CurveError::BadRow { row: i + 1 });
        }
    }
    Ok(())
}

/// Index of the interval of checked `rows` that contains `x`; the outer
/// intervals also cover everything beyond them.
pub(crate) fn interval<const N: usize>(rows: &[[f64; N]], x: f64) -> usize {
    rows.partition_point(|r| r[0] <= x)
        .saturating_sub(1)
        .min(rows.len() - 2)
}

/// Solves the tridiagonal system for the second derivatives.
fn curvature(points: &[[f64; 2]], ends: Ends) -> Vec<f64> {
    let n = points.len();
    let h = |i: usize| points[i + 1][0] - points[i][0];
    let slope = |i: usize| (points[i + 1][1] - points[i][1]) / h(i);
    let row = |i: usize| -> (f64, f64, f64, f64) {
        // (lower, diagonal, upper, right-hand side)
        match (ends, i) {
            (Ends::Natural, i) if i == 0 || i == n - 1 => (0.0, 1.0, 0.0, 0.0),
            (Ends::Rest, 0) => (0.0, 2.0 * h(0), h(0), 6.0 * slope(0)),
            (Ends::Rest, i) if i == n - 1 => (h(i - 1), 2.0 * h(i - 1), 0.0, -6.0 * slope(i - 1)),
            _ => (
                h(i - 1),
                2.0 * (h(i - 1) + h(i)),
                h(i),
                6.0 * (slope(i) - slope(i - 1)),
            ),
        }
    };
    // Thomas algorithm: stable, because the matrix is diagonally dominant.
    let mut upper = vec![0.0; n];
    let mut m = vec![0.0; n];
    for i in 0..n {
        let (lo, di, up, rhs) = row(i);
        let (prev_up, prev_m) = if i > 0 {
            (upper[i - 1], m[i - 1])
        } else {
            (0.0, 0.0)
        };
        let pivot = di - lo * prev_up;
        upper[i] = up / pivot;
        m[i] = (rhs - lo * prev_m) / pivot;
    }
    for i in (0..n - 1).rev() {
        m[i] -= upper[i] * m[i + 1];
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    fn points() -> Vec<[f64; 2]> {
        vec![[0.0, 0.0], [0.3, 1.0], [0.5, 0.2], [1.0, 0.7]]
    }

    #[test]
    fn passes_through_the_points() {
        for ends in [Ends::Rest, Ends::Natural] {
            let s = CubicSpline::new(points(), ends).unwrap();
            for [x, y] in points() {
                assert_abs_diff_eq!(s.eval(x).0, y, epsilon = 1e-12);
            }
        }
    }

    #[test]
    fn ends_meet_their_condition() {
        let rest = CubicSpline::new(points(), Ends::Rest).unwrap();
        let natural = CubicSpline::new(points(), Ends::Natural).unwrap();
        for x in [0.0, 1.0] {
            assert_abs_diff_eq!(rest.eval(x).1, 0.0, epsilon = 1e-12);
            assert_abs_diff_eq!(natural.eval(x).2, 0.0, epsilon = 1e-12);
        }
    }

    #[test]
    fn derivatives_match_differences_and_are_continuous() {
        let h = 1e-5;
        for ends in [Ends::Rest, Ends::Natural] {
            let s = CubicSpline::new(points(), ends).unwrap();
            for i in 1..100 {
                let x = f64::from(i) / 100.0;
                let (y0, d0, _) = s.eval(x - h);
                let (_, d, dd) = s.eval(x);
                let (y1, d1, _) = s.eval(x + h);
                assert_abs_diff_eq!((y1 - y0) / (2.0 * h), d, epsilon = 1e-6);
                assert_abs_diff_eq!((d1 - d0) / (2.0 * h), dd, epsilon = 1e-2);
            }
        }
    }

    #[test]
    fn continues_straight_beyond_the_ends() {
        let s = CubicSpline::new(points(), Ends::Natural).unwrap();
        let (y, d, _) = s.eval(1.0);
        assert_eq!(s.eval(1.5), (y + 0.5 * d, d, 0.0));
        let (y, d, _) = s.eval(0.0);
        assert_eq!(s.eval(-2.0), (y - 2.0 * d, d, 0.0));
    }

    #[test]
    fn two_points_at_rest_give_a_smooth_step() {
        let s = CubicSpline::new(vec![[0.0, 0.0], [1.0, 1.0]], Ends::Rest).unwrap();
        for x in [0.1, 0.5, 0.8] {
            assert_abs_diff_eq!(s.eval(x).0, x * x * (3.0 - 2.0 * x), epsilon = 1e-12);
        }
    }

    #[test]
    fn rejects_unusable_points() {
        let new = |p: &[[f64; 2]]| CubicSpline::new(p.to_vec(), Ends::Rest).unwrap_err();
        assert_eq!(new(&[[0.0, 0.0]]), CurveError::TooFewRows);
        assert_eq!(
            new(&[[0.0, 0.0], [1.0, f64::NAN]]),
            CurveError::BadRow { row: 2 }
        );
        assert_eq!(
            new(&[[0.0, 0.0], [1.0, 1.0], [1.0, 2.0]]),
            CurveError::BadRow { row: 3 }
        );
        assert_eq!(
            new(&[[0.0, -1e308], [1e-300, 1e308]]),
            CurveError::OutOfRange
        );
    }
}
