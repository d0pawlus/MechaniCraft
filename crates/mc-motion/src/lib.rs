//! Input motion laws for planar mechanism kinematics.
//!
//! An [`InputLaw`] is a sequence of [`Segment`]s played back to back. Each
//! segment starts where the previous one ended. Evaluation returns the
//! position `u`, velocity `v` and acceleration `a` of the input coordinate at
//! a given time.

mod profile;
mod spline;
mod table;

use thiserror::Error;

pub use profile::Profile;
pub use spline::{CubicSpline, Ends};
pub use table::{MAX_ROWS, MotionFile, MotionTable, parse_motion_file};

/// Errors in the description of a curve or in a motion file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub enum CurveError {
    #[error("a curve needs at least two points")]
    TooFewRows,
    #[error("row {row} is not finite or its first value does not increase")]
    BadRow { row: usize },
    #[error("line {line} does not have 2 or 4 numbers, or not as many as the lines before")]
    BadLine { line: usize },
    #[error("more than {MAX_ROWS} rows")]
    TooManyRows,
    #[error("the values are too large or too close together")]
    OutOfRange,
    #[error("the acceleration part of a trapezoidal motion must be above 0 and at most 0.5")]
    BadRamp,
}

/// One piece of an input motion law.
#[derive(Debug, Clone, PartialEq)]
pub struct Segment {
    /// Duration in seconds.
    pub duration: f64,
    /// Number of equal time intervals used when building the time grid. A
    /// value of `0` is treated as `1`.
    pub steps: u32,
    /// Factor applied to the profile. For the profiles that go from 0 to 1 it
    /// is the distance moved.
    pub displacement: f64,
    pub profile: Profile,
}

impl Segment {
    /// Constant-velocity ramp: moves by `displacement` over `duration`.
    pub fn linear(duration: f64, steps: u32, displacement: f64) -> Self {
        Self {
            duration,
            steps,
            displacement,
            profile: Profile::Linear,
        }
    }

    /// Distance between the start and the end of the segment.
    pub fn travel(&self) -> f64 {
        self.displacement * self.profile.end()
    }

    /// Motion relative to the start, at `time` after the start.
    fn eval(&self, time: f64) -> (f64, f64, f64) {
        let (d, t) = (self.displacement, self.duration);
        let (w, dw, ddw) = self.profile.eval((time / t).min(1.0));
        (d * w, d * dw / t, d * ddw / (t * t))
    }
}

/// A motion law: segments played in order, starting at position `0.0`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct InputLaw {
    pub segments: Vec<Segment>,
}

impl InputLaw {
    /// Total duration of all segments.
    pub fn duration(&self) -> f64 {
        self.segment_ends().last().copied().unwrap_or(0.0)
    }

    /// Evaluates the law at time `t`, returning `(u, v, a)`.
    ///
    /// - `t < 0` is clamped to the start: `u` is the start position and
    ///   `v = a = 0`.
    /// - At a segment boundary the segment that starts at `t` is used.
    /// - `t == duration()` returns the state at the end of the last segment.
    /// - `t > duration()` returns the end position with `v = a = 0`.
    pub fn eval(&self, t: f64) -> (f64, f64, f64) {
        if t < 0.0 {
            return (0.0, 0.0, 0.0);
        }

        let ends = self.segment_ends();
        let mut t_start = 0.0;
        let mut u_start = 0.0;
        // Velocity and acceleration at the end of the last segment.
        let mut last = (0.0, 0.0);

        for (segment, &t_end) in self.segments.iter().zip(&ends) {
            if t < t_end {
                let (u, v, a) = segment.eval(t - t_start);
                return (u_start + u, v, a);
            }
            t_start = t_end;
            u_start += segment.travel();
            if segment.duration > 0.0 {
                let (_, v, a) = segment.eval(segment.duration);
                last = (v, a);
            }
        }

        if t == t_start {
            (u_start, last.0, last.1)
        } else {
            (u_start, 0.0, 0.0)
        }
    }

    /// Time grid for all segments.
    ///
    /// Each segment with a positive duration contributes `steps` equal
    /// intervals. Zero-duration segments contribute no points. Segment joints
    /// use exactly the same end times as [`InputLaw::eval`], so the grid is
    /// strictly increasing, starts at `0.0` and ends at [`InputLaw::duration`].
    /// An empty law gives `[0.0]`.
    pub fn time_grid(&self) -> Vec<f64> {
        let ends = self.segment_ends();
        let mut grid = vec![0.0];
        let mut t_start = 0.0;

        for (segment, &t_end) in self.segments.iter().zip(&ends) {
            let duration = segment.duration;
            if duration > 0.0 {
                let steps = segment.steps.max(1);
                for i in 1..steps {
                    let point = t_start + duration * f64::from(i) / f64::from(steps);
                    if point > grid[grid.len() - 1] && point < t_end {
                        grid.push(point);
                    }
                }
                if t_end > grid[grid.len() - 1] {
                    grid.push(t_end);
                }
            }
            t_start = t_end;
        }

        grid
    }

    /// End time of each segment, accumulated in order. Shared by `eval`,
    /// `duration` and `time_grid` so that all three agree bit for bit.
    fn segment_ends(&self) -> Vec<f64> {
        let mut ends = Vec::with_capacity(self.segments.len());
        let mut t = 0.0;
        for segment in &self.segments {
            t += segment.duration;
            ends.push(t);
        }
        ends
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;
    use std::f64::consts::PI;

    const POS_TOL: f64 = 1e-9;
    const VEL_TOL: f64 = 1e-8;
    const ACC_TOL: f64 = 1e-6;

    fn two_segment_law() -> InputLaw {
        InputLaw {
            segments: vec![
                Segment::linear(1.0, 10, 1.0),
                Segment::linear(2.0, 10, -1.0),
            ],
        }
    }

    #[test]
    fn linear_eval() {
        let law = InputLaw {
            segments: vec![Segment::linear(1.0, 36, 2.0 * PI)],
        };
        let (u, v, a) = law.eval(0.5);
        assert_abs_diff_eq!(u, PI, epsilon = POS_TOL);
        assert_abs_diff_eq!(v, 2.0 * PI, epsilon = VEL_TOL);
        assert_abs_diff_eq!(a, 0.0, epsilon = ACC_TOL);
    }

    #[test]
    fn segments_chain() {
        let law = two_segment_law();
        assert_abs_diff_eq!(law.eval(1.0).0, 1.0, epsilon = POS_TOL);
        assert_abs_diff_eq!(law.eval(3.0).0, 0.0, epsilon = POS_TOL);
        assert_abs_diff_eq!(law.eval(2.0).1, -0.5, epsilon = VEL_TOL);
    }

    #[test]
    fn time_grid_counts() {
        let grid = two_segment_law().time_grid();
        assert_eq!(grid.len(), 21);
        assert_abs_diff_eq!(grid[0], 0.0, epsilon = POS_TOL);
        assert_abs_diff_eq!(grid[20], 3.0, epsilon = POS_TOL);
        assert_abs_diff_eq!(grid[10], 1.0, epsilon = POS_TOL);
    }

    #[test]
    fn eval_clamps_beyond_end() {
        let (u, v, a) = two_segment_law().eval(5.0);
        assert_abs_diff_eq!(u, 0.0, epsilon = POS_TOL);
        assert_abs_diff_eq!(v, 0.0, epsilon = VEL_TOL);
        assert_abs_diff_eq!(a, 0.0, epsilon = ACC_TOL);
    }

    #[test]
    fn eval_clamps_before_start() {
        assert_eq!(two_segment_law().eval(-1.0), (0.0, 0.0, 0.0));
    }

    #[test]
    fn grid_last_point_matches_eval_end_bitwise() {
        // d * n / n is not always d in IEEE doubles, so the last grid point
        // must be the same accumulated end time that eval and duration use.
        let law = InputLaw {
            segments: vec![Segment::linear(0.1, 3, 1.0)],
        };
        let grid = law.time_grid();
        assert_eq!(*grid.last().unwrap(), law.duration());
        let (_, v, _) = law.eval(*grid.last().unwrap());
        assert_eq!(v, 1.0 / 0.1);
    }

    #[test]
    fn grid_joints_match_eval_segment_ends() {
        let law = two_segment_law();
        let ends = law.segment_ends();
        let grid = law.time_grid();
        assert_eq!(grid[10], ends[0]);
        assert_eq!(grid[20], ends[1]);
        assert_eq!(*grid.last().unwrap(), law.duration());
        // The joint belongs to the segment that starts there.
        assert_abs_diff_eq!(law.eval(1.0).1, -0.5, epsilon = VEL_TOL);
    }

    #[test]
    fn zero_duration_segment_adds_no_points() {
        let law = InputLaw {
            segments: vec![Segment::linear(0.0, 5, 1.0), Segment::linear(1.0, 2, 1.0)],
        };
        let grid = law.time_grid();
        assert_eq!(grid, vec![0.0, 0.5, 1.0]);
    }

    #[test]
    fn mixed_profiles_join_and_match_differences() {
        let law = InputLaw {
            segments: vec![
                Segment {
                    profile: Profile::Harmonic,
                    ..Segment::linear(0.7, 10, 2.0)
                },
                Segment {
                    profile: Profile::spline(vec![[0.0, 0.0], [0.4, 1.0], [1.0, 0.0]]).unwrap(),
                    ..Segment::linear(1.1, 10, -3.0)
                },
                Segment {
                    profile: Profile::table(vec![[0.0, 1.0, 0.0, 0.0], [2.0, 1.5, 0.3, 0.0]])
                        .unwrap(),
                    ..Segment::linear(2.0, 10, 1.0)
                },
            ],
        };
        assert_abs_diff_eq!(law.eval(0.7).0, 2.0, epsilon = 1e-12);
        assert_abs_diff_eq!(law.eval(1.8).0, 2.0, epsilon = 1e-12);
        // The table keeps its own time scale: the duration is that of the file.
        let end = law.eval(law.duration());
        assert_abs_diff_eq!(end.0, 2.5, epsilon = 1e-12);
        assert_abs_diff_eq!(end.1, 0.3, epsilon = 1e-12);

        let h = 1e-6;
        for i in 0..200 {
            let t = (f64::from(i) + 0.37) * law.duration() / 200.0;
            let ((u0, v0, _), (_, v, a), (u1, v1, _)) =
                (law.eval(t - h), law.eval(t), law.eval(t + h));
            assert_abs_diff_eq!((u1 - u0) / (2.0 * h), v, epsilon = 1e-5);
            assert_abs_diff_eq!((v1 - v0) / (2.0 * h), a, epsilon = 1e-3);
        }
    }

    #[test]
    fn grid_does_not_depend_on_the_profile() {
        let linear = two_segment_law();
        let mut other = linear.clone();
        other.segments[0].profile = Profile::Cycloidal;
        other.segments[1].profile =
            Profile::table(vec![[0.0, 0.0, 0.0, 0.0], [7.0, 1.0, 0.0, 0.0]]).unwrap();
        assert_eq!(linear.time_grid(), other.time_grid());
    }
}
