//! Linkages of which a coupler point moves on an almost straight line.

use std::f64::consts::TAU;

use mc_edit::Step;

use crate::four_bar::{FourBar, STEPS, full_motion};
use crate::vector::{Point, scale};
use crate::{Design, SynthError};

/// Classic approximate straight-line linkages.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LineLinkage {
    Watt,
    Roberts,
    Chebyshev,
    Hoecken,
    Evans,
}

/// Proportions, and the motion for which the line is straight.
struct Shape {
    /// Linkage in the middle of the straight part.
    middle: FourBar,
    /// Turn of the crank from the middle at which the line starts and ends.
    straight: [f64; 2],
    /// The crank turns fully; the line is straight for a part of the turn.
    full_turn: bool,
}

impl LineLinkage {
    pub const ALL: [Self; 5] = [
        Self::Watt,
        Self::Roberts,
        Self::Chebyshev,
        Self::Hoecken,
        Self::Evans,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Watt => "Watt",
            Self::Roberts => "Roberts",
            Self::Chebyshev => "Chebyshev",
            Self::Hoecken => "Hoecken",
            Self::Evans => "Evans",
        }
    }

    fn shape(self) -> Shape {
        let linkage = |a0, a, b, b0, tracer| FourBar {
            a0,
            a,
            b,
            b0,
            tracer: Some(tracer),
        };
        let swing = |angle: f64| [-angle.to_radians(), angle.to_radians()];
        match self {
            // Two level arms joined by a short upright link; its middle moves
            // up and down.
            Self::Watt => Shape {
                middle: linkage(
                    [-1.0, 0.25],
                    [0.0, 0.25],
                    [0.0, -0.25],
                    [1.0, -0.25],
                    [0.0, 0.0],
                ),
                straight: swing(18.0),
                full_turn: false,
            },
            // The tip of a triangle moves between the supports. The arms are as
            // long as its sides, the coupler is half as long as the ground.
            Self::Roberts => {
                let arm: f64 = 0.7;
                let height = (arm * arm - 0.0625).sqrt();
                Shape {
                    middle: linkage(
                        [0.0, 0.0],
                        [0.25, height],
                        [0.75, height],
                        [1.0, 0.0],
                        [0.5, 0.0],
                    ),
                    straight: swing(15.0),
                    full_turn: false,
                }
            }
            // Crossed arms 5, coupler 2, ground 4; the middle of the coupler
            // moves. The coupler is upright at both ends of the line.
            Self::Chebyshev => Shape {
                middle: linkage([0.0, 0.0], [3.0, 4.0], [1.0, 4.0], [4.0, 0.0], [2.0, 4.0]),
                straight: [(-15f64).to_radians(), 0.75f64.atan()],
                full_turn: false,
            },
            // Crank 1, ground 2, coupler and rocker 2.5; the coupler is twice
            // as long as to its joint.
            Self::Hoecken => Shape {
                middle: linkage([0.0, 0.0], [-1.0, 0.0], [0.5, 2.0], [2.0, 0.0], [2.0, 4.0]),
                straight: swing(90.0),
                full_turn: true,
            },
            // A link of length 2 held in the middle by the crank. One end is
            // guided by a long arm instead of a slider, the other end moves at
            // a right angle to it.
            Self::Evans => {
                let arm: f64 = 3.0;
                // Middle of the short path of the guided end.
                let x = 1.0 + 30f64.to_radians().cos();
                Shape {
                    middle: linkage(
                        [0.0, 0.0],
                        [1.0, 0.0],
                        [2.0, 0.0],
                        [x, (arm * arm - (2.0 - x) * (2.0 - x)).sqrt()],
                        [0.0, 0.0],
                    ),
                    straight: swing(30.0),
                    full_turn: false,
                }
            }
        }
    }
}

/// Linkage with a straight line of the given length, driven along it.
pub fn straight_line(kind: LineLinkage, length: f64) -> Result<Design, SynthError> {
    if !length.is_finite() {
        return Err(SynthError::NotFinite);
    }
    if length <= 0.0 {
        return Err(SynthError::BadLength);
    }
    let shape = kind.shape();
    let [from, to] = shape.straight;
    let start = shape
        .middle
        .turned(from)
        .ok_or(SynthError::CannotAssemble)?;

    // Extent of the path on the straight part, for size 1.
    let motion = [Step::linear(1.0, STEPS, to - from)];
    let sketch = start.sketch(&motion)?;
    let path = tracer_path(&sketch).ok_or(SynthError::CannotAssemble)?;
    let extent = |axis: usize| {
        let values = path.iter().map(|p| p[axis]);
        values.clone().fold(f64::MIN, f64::max) - values.fold(f64::MAX, f64::min)
    };
    let (stroke, deviation) = (extent(0).max(extent(1)), extent(0).min(extent(1)));

    let linkage = start.map(|p| scale(p, length / stroke));
    let travel = if shape.full_turn { TAU } else { to - from };
    let mut notes = vec![format!(
        "Deviation from a straight line: {:.2} % of its length.",
        100.0 * deviation / stroke
    )];
    if shape.full_turn {
        notes.push("The crank turns fully; the line is straight for half a turn.".to_owned());
    }
    Ok(Design {
        sketch: linkage.sketch(&[Step::linear(1.0, STEPS, travel)])?,
        traced: linkage.tracer_node(),
        notes,
    })
}

/// Path of the tracer; `None` when the linkage jams.
fn tracer_path(sketch: &mc_edit::Sketch) -> Option<Vec<Point>> {
    let mechanism = sketch.compile().ok()?.mechanism;
    let (x, y) = mechanism.node(5)?;
    let states = full_motion(sketch)?.states;
    Some(states.iter().map(|s| [s.q[x.0], s.q[y.0]]).collect())
}
