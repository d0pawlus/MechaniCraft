//! Cubic interpolation with continuous second derivative.

use crate::CurveError;

/// Condition at both ends of a [`CubicSpline`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ends {
    /// Zero slope: a motion that starts and stops at rest.
    Rest,
    /// Zero curvature.
    Natural,
    /// The end continues smoothly at the start. The first and the last `y` have
    /// to be equal.
    Periodic,
}

/// Cubic spline `y(x)` through given points, twice continuously
/// differentiable. Beyond its ends it continues as a straight line, or repeats
/// itself when it is periodic.
#[derive(Debug, Clone, PartialEq)]
pub struct CubicSpline {
    points: Vec<[f64; 2]>,
    /// Second derivative at every point.
    curvature: Vec<f64>,
    periodic: bool,
}

impl CubicSpline {
    /// Spline through `points`, given as `[x, y]` with increasing `x`.
    pub fn new(points: Vec<[f64; 2]>, ends: Ends) -> Result<Self, CurveError> {
        check_rows(&points)?;
        let periodic = ends == Ends::Periodic;
        if periodic && points.len() < 3 {
            return Err(CurveError::TooFewRows);
        }
        let last = points.len() - 1;
        if periodic && points[last][1] != points[0][1] {
            return Err(CurveError::BadRow { row: last + 1 });
        }
        let curvature = if periodic {
            periodic_curvature(&points)
        } else {
            curvature(&points, ends)
        };
        // Values that are finite but huge can overflow in the differences.
        if !curvature.iter().all(|m| m.is_finite()) {
            return Err(CurveError::OutOfRange);
        }
        Ok(Self {
            points,
            curvature,
            periodic,
        })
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
        let outside = x < first || x > last;
        if outside && self.periodic {
            return self.eval(first + (x - first).rem_euclid(last - first));
        }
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
    tridiagonal((0..n).map(row))
}

/// Second derivatives of a spline that repeats itself.
fn periodic_curvature(points: &[[f64; 2]]) -> Vec<f64> {
    // The last point is the first one again.
    let n = points.len() - 1;
    let h = |i: usize| points[i + 1][0] - points[i][0];
    let slope = |i: usize| (points[i + 1][1] - points[i][1]) / h(i);
    let before = |i: usize| (i + n - 1) % n;
    let diagonal = |i: usize| 2.0 * (h(before(i)) + h(i));
    let rhs = |i: usize| 6.0 * (slope(i) - slope(before(i)));
    // The first and the last row also have an entry in the opposite corner,
    // which is the same in both. They are split off (Sherman-Morrison).
    let corner = h(n - 1);
    let shift = -diagonal(0);
    let solve = |rhs: &dyn Fn(usize) -> f64| {
        tridiagonal((0..n).map(|i| {
            let di = match i {
                0 => diagonal(0) - shift,
                _ if i == n - 1 => diagonal(i) - corner * corner / shift,
                _ => diagonal(i),
            };
            let lo = if i == 0 { 0.0 } else { h(i - 1) };
            let up = if i == n - 1 { 0.0 } else { h(i) };
            (lo, di, up, rhs(i))
        }))
    };
    let mut m = solve(&rhs);
    let z = solve(&|i| match i {
        0 => shift,
        _ if i == n - 1 => corner,
        _ => 0.0,
    });
    let part = |v: &[f64]| v[0] + corner / shift * v[n - 1];
    let factor = part(&m) / (1.0 + part(&z));
    for (m, z) in m.iter_mut().zip(&z) {
        *m -= factor * z;
    }
    m.push(m[0]);
    m
}

/// Solves a tridiagonal system given by rows of the lower, diagonal and upper
/// entry and the right-hand side.
fn tridiagonal(rows: impl Iterator<Item = (f64, f64, f64, f64)>) -> Vec<f64> {
    // Thomas algorithm: stable, because the matrix is diagonally dominant.
    let (mut upper, mut m) = (Vec::new(), Vec::<f64>::new());
    for (lo, di, up, rhs) in rows {
        let prev_up = upper.last().copied().unwrap_or(0.0);
        let prev_m = m.last().copied().unwrap_or(0.0);
        let pivot = di - lo * prev_up;
        upper.push(up / pivot);
        m.push((rhs - lo * prev_m) / pivot);
    }
    for i in (0..m.len().saturating_sub(1)).rev() {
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

    #[test]
    fn periodic_spline_is_smooth_where_it_closes_and_repeats() {
        for points in [
            vec![[0.0, 1.0], [1.0, 3.0], [2.5, 1.0]],
            vec![[0.0, 0.0], [0.3, 1.0], [0.5, 0.2], [1.0, 0.7], [1.4, 0.0]],
        ] {
            let s = CubicSpline::new(points.clone(), Ends::Periodic).unwrap();
            let (first, last) = s.range();
            for [x, y] in points {
                assert_abs_diff_eq!(s.eval(x).0, y, epsilon = 1e-12);
                // No jump of the slope or curvature at any point.
                let (a, b) = (s.eval(x - 1e-9), s.eval(x + 1e-9));
                assert_abs_diff_eq!(a.1, b.1, epsilon = 1e-6);
                assert_abs_diff_eq!(a.2, b.2, epsilon = 1e-5);
            }
            let (here, later) = (s.eval(first + 0.2), s.eval(3.0 * last + 0.2));
            assert_abs_diff_eq!(here.0, later.0, epsilon = 1e-12);
        }
        let open = vec![[0.0, 0.0], [1.0, 1.0], [2.0, 0.5]];
        let error = CubicSpline::new(open, Ends::Periodic).unwrap_err();
        assert_eq!(error, CurveError::BadRow { row: 3 });
    }

    #[test]
    fn periodic_spline_follows_a_sine() {
        let n = 24;
        let x = |i: i32| std::f64::consts::TAU * f64::from(i) / f64::from(n);
        let mut points: Vec<_> = (0..n).map(|i| [x(i), x(i).sin()]).collect();
        points.push([x(n), 0.0]);
        let s = CubicSpline::new(points, Ends::Periodic).unwrap();
        for i in 0..200 {
            let x = 0.05 * f64::from(i);
            assert_abs_diff_eq!(s.eval(x).0, x.sin(), epsilon = 2e-5);
            assert_abs_diff_eq!(s.eval(x).2, -x.sin(), epsilon = 2e-2);
        }
    }
}
