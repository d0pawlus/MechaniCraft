//! Smooth planar curves that guide a node.

use mc_motion::{CubicSpline, CurveError, Ends};

/// Steps between two points when looking for the closest place on a curve.
const SEARCH_STEPS: u32 = 32;
const REFINE_STEPS: usize = 60;

/// Curve with a continuous second derivative through a list of points. Beyond
/// its ends it continues as a straight line; a closed one starts again.
///
/// Its parameter is the length of the polygon through the points, which is
/// close to the length along the curve.
#[derive(Debug, Clone, PartialEq)]
pub struct Path {
    x: CubicSpline,
    y: CubicSpline,
    closed: bool,
}

impl Path {
    /// Curve through at least two points, neighbours being different.
    pub fn new(points: &[[f64; 2]]) -> Result<Self, CurveError> {
        Self::through(points, Ends::Natural)
    }

    /// Closed curve through at least three points, neighbours being different.
    /// The last point is not the first one again.
    pub fn closed(points: &[[f64; 2]]) -> Result<Self, CurveError> {
        if points.len() < 3 {
            return Err(CurveError::TooFewRows);
        }
        let round: Vec<_> = points.iter().chain(&points[..1]).copied().collect();
        Self::through(&round, Ends::Periodic)
    }

    fn through(points: &[[f64; 2]], ends: Ends) -> Result<Self, CurveError> {
        let mut s = 0.0;
        let mut previous = points.first().copied().unwrap_or_default();
        let mut axes = [Vec::new(), Vec::new()];
        for &p in points {
            s += (p[0] - previous[0]).hypot(p[1] - previous[1]);
            previous = p;
            for (axis, rows) in axes.iter_mut().enumerate() {
                rows.push([s, p[axis]]);
            }
        }
        let [x, y] = axes.map(|rows| CubicSpline::new(rows, ends));
        Ok(Self {
            x: x?,
            y: y?,
            closed: ends == Ends::Periodic,
        })
    }

    /// The points the curve was made from.
    pub fn points(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        let ys = self.y.points().iter();
        let all = self.x.points().iter().zip(ys).map(|(x, y)| [x[1], y[1]]);
        all.take(self.x.points().len() - usize::from(self.closed))
    }

    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// Parameter at the last point, or after one round of a closed curve; it is
    /// 0 at the first one.
    pub fn end(&self) -> f64 {
        self.x.range().1
    }

    /// Position and its first two derivatives at `s`.
    pub fn eval(&self, s: f64) -> [[f64; 2]; 3] {
        let ((x, dx, ddx), (y, dy, ddy)) = (self.x.eval(s), self.y.eval(s));
        [[x, y], [dx, dy], [ddx, ddy]]
    }

    /// Positions for drawing, with `steps` steps between neighbouring points.
    pub fn sample(&self, steps: u32) -> Vec<[f64; 2]> {
        self.parameters(steps).map(|s| self.eval(s)[0]).collect()
    }

    fn parameters(&self, steps: u32) -> impl Iterator<Item = f64> + '_ {
        let knots = self.x.points();
        let inner = knots.windows(2).flat_map(move |w| {
            let (a, b) = (w[0][0], w[1][0]);
            (0..steps).map(move |i| a + (b - a) * f64::from(i) / f64::from(steps))
        });
        inner.chain([self.end()])
    }

    /// Parameter of the place on the curve closest to `p`, and its distance.
    pub fn closest(&self, p: [f64; 2]) -> (f64, f64) {
        let distance = |s: f64| {
            let [c, ..] = self.eval(s);
            (c[0] - p[0]).hypot(c[1] - p[1])
        };
        let all: Vec<f64> = self.parameters(SEARCH_STEPS).collect();
        let nearest = (0..all.len()).min_by(|&i, &j| distance(all[i]).total_cmp(&distance(all[j])));
        // `new` guarantees at least two points.
        let i = nearest.unwrap_or(0);
        let mut best = (all[i], distance(all[i]));
        let last = all.len() - 1;
        let mut low = all[i.saturating_sub(1)];
        let mut high = all[(i + 1).min(last)];
        if self.closed && i == 0 {
            low = all[last - 1] - self.end();
        } else if self.closed && i == last {
            high = all[1] + self.end();
        }
        for _ in 0..REFINE_STEPS {
            let third = (high - low) / 3.0;
            let (a, b) = (low + third, high - third);
            let (da, db) = (distance(a), distance(b));
            for (s, d) in [(a, da), (b, db)] {
                // Strict, so that a point the curve was made from wins.
                if d < best.1 {
                    best = (s, d);
                }
            }
            if da < db {
                high = b;
            } else {
                low = a;
            }
        }
        if self.closed {
            best.0 = best.0.rem_euclid(self.end());
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    fn bend() -> Path {
        Path::new(&[[0.0, 0.0], [1.0, 0.5], [2.0, 0.0], [2.0, -1.0]]).unwrap()
    }

    #[test]
    fn passes_through_its_points_and_continues_straight() {
        let path = bend();
        for p in path.points() {
            assert_eq!(path.closest(p).1, 0.0);
        }
        let (end, over) = (path.eval(path.end()), path.eval(path.end() + 2.0));
        for axis in 0..2 {
            let straight = end[0][axis] + 2.0 * end[1][axis];
            assert_abs_diff_eq!(over[0][axis], straight, epsilon = 1e-12);
        }
        assert_eq!(path.sample(4).len(), 13);
    }

    #[test]
    fn closest_place_between_points_is_found() {
        let path = bend();
        let on_curve = path.eval(1.7)[0];
        let (s, distance) = path.closest(on_curve);
        assert_abs_diff_eq!(s, 1.7, epsilon = 1e-6);
        assert!(distance < 1e-7);
        let straight = Path::new(&[[0.0, 0.0], [2.0, 0.0]]).unwrap();
        let (s, distance) = straight.closest([0.7, 0.3]);
        assert_abs_diff_eq!(s, 0.7, epsilon = 1e-6);
        assert_abs_diff_eq!(distance, 0.3, epsilon = 1e-9);
    }

    #[test]
    fn closed_curve_goes_round() {
        let square = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]];
        let path = Path::closed(&square).unwrap();
        assert_eq!(path.points().collect::<Vec<_>>(), square);
        for p in square {
            assert_eq!(path.closest(p).1, 0.0);
        }
        // Just before the start.
        let s = path.end() - 0.01;
        let (found, distance) = path.closest(path.eval(s)[0]);
        assert_abs_diff_eq!(found, s, epsilon = 1e-6);
        assert!(distance < 1e-7);
        for (a, b) in path.eval(0.3).iter().zip(path.eval(0.3 + path.end())) {
            assert_abs_diff_eq!(a[0], b[0], epsilon = 1e-12);
        }
        assert!(Path::closed(&square[..2]).is_err());
    }

    #[test]
    fn unusable_points_are_rejected() {
        for points in [
            &[][..],
            &[[0.0, 0.0]],
            &[[0.0, 0.0], [0.0, 0.0]],
            &[[0.0, 0.0], [f64::NAN, 1.0]],
        ] {
            assert!(Path::new(points).is_err(), "{points:?}");
        }
    }
}
