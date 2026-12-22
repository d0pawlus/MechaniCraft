//! How a segment gets from its start to its end.

use std::f64::consts::{PI, TAU};

use crate::CurveError;
use crate::spline::{CubicSpline, Ends};
use crate::table::MotionTable;

/// Course of a motion over one segment, as a function of `s`, the fraction of
/// the duration that has passed.
///
/// The first five go from 0 to 1. A curve starts at 0 as well (its first value
/// is subtracted) but may end anywhere, e.g. at 0 for a return motion.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Profile {
    /// Constant velocity.
    #[default]
    Linear,
    /// Half a cosine wave: at rest at both ends, with a jump in acceleration.
    Harmonic,
    /// Sinusoidal acceleration: velocity and acceleration are 0 at both ends.
    Cycloidal,
    /// Polynomial `10 s³ − 15 s⁴ + 6 s⁵`: velocity and acceleration are 0 at
    /// both ends.
    Polynomial,
    /// Trapezoidal velocity: constant acceleration during the fraction `ramp`
    /// of the duration, constant velocity, constant deceleration.
    Trapezoidal { ramp: f64 },
    /// Cubic spline that starts and stops at rest.
    Spline(CubicSpline),
    /// Samples of position, velocity and acceleration.
    Table(MotionTable),
}

impl Profile {
    /// Trapezoidal velocity profile; `ramp` must lie in `(0, 0.5]`.
    pub fn trapezoidal(ramp: f64) -> Result<Self, CurveError> {
        if ramp > 0.0 && ramp <= 0.5 {
            Ok(Self::Trapezoidal { ramp })
        } else {
            Err(CurveError::BadRamp)
        }
    }

    /// Spline through `points` `[x, y]`. The range of `x` is stretched to the
    /// duration of the segment.
    pub fn spline(points: Vec<[f64; 2]>) -> Result<Self, CurveError> {
        CubicSpline::new(points, Ends::Rest).map(Self::Spline)
    }

    /// Motion through `rows` `[t, u, v, a]`. The range of `t` is stretched to
    /// the duration of the segment.
    pub fn table(rows: Vec<[f64; 4]>) -> Result<Self, CurveError> {
        MotionTable::new(rows).map(Self::Table)
    }

    /// Value and first two derivatives with respect to `s` in `0..=1`.
    pub fn eval(&self, s: f64) -> (f64, f64, f64) {
        match self {
            Self::Linear => (s, 1.0, 0.0),
            Self::Harmonic => {
                let (sin, cos) = (PI * s).sin_cos();
                (0.5 * (1.0 - cos), 0.5 * PI * sin, 0.5 * PI * PI * cos)
            }
            Self::Cycloidal => {
                let (sin, cos) = (TAU * s).sin_cos();
                (s - sin / TAU, 1.0 - cos, TAU * sin)
            }
            Self::Polynomial => (
                s * s * s * (10.0 + s * (6.0 * s - 15.0)),
                30.0 * s * s * (1.0 - s) * (1.0 - s),
                60.0 * s * (1.0 - s) * (1.0 - 2.0 * s),
            ),
            Self::Trapezoidal { ramp } => {
                let peak = 1.0 / (1.0 - ramp);
                let left = 1.0 - s;
                if s < *ramp {
                    (0.5 * peak * s * s / ramp, peak * s / ramp, peak / ramp)
                } else if left < *ramp {
                    (
                        1.0 - 0.5 * peak * left * left / ramp,
                        peak * left / ramp,
                        -peak / ramp,
                    )
                } else {
                    (peak * (s - 0.5 * ramp), peak, 0.0)
                }
            }
            Self::Spline(c) => stretched(c.range(), s, |x| c.eval(x)),
            Self::Table(c) => stretched(c.range(), s, |x| c.eval(x)),
        }
    }

    /// Value at the end of the segment.
    pub fn end(&self) -> f64 {
        match self {
            Self::Spline(_) | Self::Table(_) => self.eval(1.0).0,
            // Exactly, so that joints do not drift.
            _ => 1.0,
        }
    }
}

/// Evaluates `curve` on `range` as a function of `s` in `0..=1`, starting at 0.
fn stretched(
    (first, last): (f64, f64),
    s: f64,
    curve: impl Fn(f64) -> (f64, f64, f64),
) -> (f64, f64, f64) {
    let length = last - first;
    let (y, d, dd) = curve((first + s * length).min(last));
    (y - curve(first).0, d * length, dd * length * length)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    fn all() -> Vec<Profile> {
        vec![
            Profile::Linear,
            Profile::Harmonic,
            Profile::Cycloidal,
            Profile::Polynomial,
            Profile::trapezoidal(0.25).unwrap(),
            Profile::trapezoidal(0.5).unwrap(),
            Profile::spline(vec![[2.0, 1.0], [3.0, 2.5], [6.0, 0.5]]).unwrap(),
            Profile::table(vec![
                [1.0, 3.0, 0.0, 0.0],
                [1.5, 4.0, 1.0, -2.0],
                [3.0, 2.0, 0.5, 1.0],
            ])
            .unwrap(),
        ]
    }

    #[test]
    fn profiles_start_at_zero_and_end_at_their_end() {
        for p in all() {
            assert_abs_diff_eq!(p.eval(0.0).0, 0.0, epsilon = 1e-15);
            assert_abs_diff_eq!(p.eval(1.0).0, p.end(), epsilon = 1e-12);
        }
        assert_abs_diff_eq!(all()[6].end(), -0.5, epsilon = 1e-12);
        assert_abs_diff_eq!(all()[7].end(), -1.0, epsilon = 1e-12);
    }

    #[test]
    fn derivatives_match_differences() {
        let h = 1e-6;
        for p in all() {
            // Offset, to stay away from jumps in acceleration.
            for i in 0..97 {
                let s = (f64::from(i) + 0.4) / 97.0;
                let (w0, d0, _) = p.eval(s - h);
                let (_, d, dd) = p.eval(s);
                let (w1, d1, _) = p.eval(s + h);
                assert_abs_diff_eq!((w1 - w0) / (2.0 * h), d, epsilon = 1e-6);
                assert_abs_diff_eq!((d1 - d0) / (2.0 * h), dd, epsilon = 1e-3);
            }
        }
    }

    #[test]
    fn smooth_profiles_start_and_stop_without_a_jolt() {
        for p in [Profile::Cycloidal, Profile::Polynomial] {
            for s in [0.0, 1.0] {
                let (_, d, dd) = p.eval(s);
                assert_abs_diff_eq!(d, 0.0, epsilon = 1e-12);
                assert_abs_diff_eq!(dd, 0.0, epsilon = 1e-12);
            }
        }
    }

    #[test]
    fn ramp_must_leave_room_for_both_ends() {
        for ramp in [0.0, -0.1, 0.51, f64::NAN] {
            assert_eq!(Profile::trapezoidal(ramp), Err(CurveError::BadRamp));
        }
    }
}
