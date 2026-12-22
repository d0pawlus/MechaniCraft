//! Four-bar linkages: assembly, type and range of motion.

use std::f64::consts::{FRAC_PI_2, TAU};

use mc_core::{Trajectory, analyze};
use mc_edit::{End, LinkShape, Sketch, Step};

use crate::vector::{Point, add, body_shares, cross, direction, distance, on_body, polar, sub};
use crate::{Design, SynthError};

/// Steps of a motion.
pub(crate) const STEPS: u32 = 120;
/// Part of a limited range left free at each end, where the linkage jams.
const MARGIN: f64 = 0.02;
/// Relative difference of lengths that counts as equal.
const SAME: f64 = 1e-9;

/// Link lengths of a four-bar linkage.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lengths {
    pub ground: f64,
    pub crank: f64,
    pub coupler: f64,
    pub rocker: f64,
}

/// What the links can do, after Grashof.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    CrankRocker,
    /// Crank and rocker both turn fully.
    DoubleCrank,
    /// The other link turns fully, the crank only swings.
    RockerCrank,
    /// Only the coupler turns fully.
    DoubleRocker,
    /// No link turns fully.
    TripleRocker,
    /// The links can all lie on one line, where the motion is undefined.
    ChangePoint,
}

impl std::fmt::Display for Kind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::CrankRocker => "Crank-rocker: the crank turns fully, the other link swings.",
            Self::DoubleCrank => "Double crank: both links turn fully.",
            Self::RockerCrank => {
                "Rocker-crank: the driven link swings, the other could turn fully."
            }
            Self::DoubleRocker => "Double rocker: both links swing.",
            Self::TripleRocker => "Triple rocker: no link turns fully.",
            Self::ChangePoint => {
                "Change point: all links can lie on one line, where the motion is undefined."
            }
        })
    }
}

impl Lengths {
    fn check(&self) -> Result<(), SynthError> {
        let all = [self.ground, self.crank, self.coupler, self.rocker];
        if all.iter().any(|l| !l.is_finite()) {
            return Err(SynthError::NotFinite);
        }
        if all.iter().any(|&l| l <= 0.0) {
            return Err(SynthError::BadLength);
        }
        let (longest, sum) = (all.into_iter().fold(0.0, f64::max), all.iter().sum::<f64>());
        if longest >= sum - longest {
            return Err(SynthError::CannotAssemble);
        }
        Ok(())
    }

    pub fn kind(&self) -> Kind {
        let mut all = [self.ground, self.crank, self.coupler, self.rocker];
        all.sort_by(f64::total_cmp);
        let [shortest, second, third, longest] = all;
        let difference = shortest + longest - second - third;
        if difference.abs() <= SAME * longest {
            Kind::ChangePoint
        } else if difference > 0.0 {
            Kind::TripleRocker
        } else if self.ground == shortest {
            Kind::DoubleCrank
        } else if self.crank == shortest {
            Kind::CrankRocker
        } else if self.rocker == shortest {
            Kind::RockerCrank
        } else {
            Kind::DoubleRocker
        }
    }

    /// Range of the crank angle from the ground line in which the linkage can
    /// be assembled; `None` when the crank turns fully.
    pub fn crank_range(&self) -> Option<[f64; 2]> {
        let (d, a) = (self.ground, self.crank);
        let cos = |reach: f64| (a * a + d * d - reach * reach) / (2.0 * a * d);
        let highest = cos(self.coupler - self.rocker);
        let lowest = cos(self.coupler + self.rocker);
        let near = highest <= 1.0 + SAME;
        let far = lowest >= -1.0 - SAME;
        let angle = |cos: f64| cos.clamp(-1.0, 1.0).acos();
        match (near, far) {
            (false, false) => None,
            (true, false) => Some([angle(highest), TAU - angle(highest)]),
            (false, true) => Some([-angle(lowest), angle(lowest)]),
            (true, true) => Some([angle(highest), angle(lowest)]),
        }
    }
}

/// A four-bar linkage in one position.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FourBar {
    /// Support of the crank.
    pub a0: Point,
    /// Joint of crank and coupler.
    pub a: Point,
    /// Joint of coupler and rocker.
    pub b: Point,
    /// Support of the rocker.
    pub b0: Point,
    /// Point on the coupler whose path is of interest.
    pub tracer: Option<Point>,
}

impl FourBar {
    pub fn lengths(&self) -> Lengths {
        Lengths {
            ground: distance(self.a0, self.b0),
            crank: distance(self.a0, self.a),
            coupler: distance(self.a, self.b),
            rocker: distance(self.b0, self.b),
        }
    }

    /// The same linkage, assembled the same way, with the crank turned.
    pub fn turned(&self, angle: f64) -> Option<Self> {
        let l = self.lengths();
        let a = add(self.a0, polar(l.crank, direction(self.a0, self.a) + angle));
        let side = cross(sub(self.b0, self.a), sub(self.b, self.a)) >= 0.0;
        let b = meet(a, l.coupler, self.b0, l.rocker, side)?;
        let tracer = self
            .tracer
            .map(|p| on_body(a, b, body_shares(self.a, self.b, p)));
        Some(Self {
            a,
            b,
            tracer,
            ..*self
        })
    }

    pub(crate) fn map(&self, f: impl Fn(Point) -> Point) -> Self {
        Self {
            a0: f(self.a0),
            a: f(self.a),
            b: f(self.b),
            b0: f(self.b0),
            tracer: self.tracer.map(f),
        }
    }

    /// Sketch with a motor that turns the crank. Nodes are 1 to 4 in the order
    /// of the fields, and 5 for the tracer.
    pub fn sketch(&self, motion: &[Step]) -> Result<Sketch, SynthError> {
        let mut s = Sketch::default();
        let beam = LinkShape::Beam;
        let crank = s.add_link(beam, End::Point(self.a0), End::Point(self.a))?;
        let coupler = s.add_link(beam, End::Node(2), End::Point(self.b))?;
        s.add_link(beam, End::Node(3), End::Point(self.b0))?;
        s.set_support(1, true, true)?;
        s.set_support(4, true, true)?;
        if let Some(p) = self.tracer {
            // Joined rigidly, because the point may lie on the line of the
            // coupler, where a triangle would be singular. The arm starts at
            // the joint that is further away.
            let from = if distance(p, self.a) >= distance(p, self.b) {
                2
            } else {
                3
            };
            let arm = s.add_link(beam, End::Node(from), End::Point(p))?;
            s.set_welded(coupler, arm, true)?;
        }
        let drive = s.add_drive(crank)?;
        for input in &mut s.inputs {
            if input.element == drive.element {
                input.motion = motion.to_vec();
            }
        }
        s.compile()?;
        Ok(s)
    }

    pub(crate) fn tracer_node(&self) -> Option<u32> {
        self.tracer.map(|_| 5)
    }
}

/// Point at distance `r` from `p` and `s` from `q`, on the left of the line
/// from `p` to `q` if `left`.
fn meet(p: Point, r: f64, q: Point, s: f64, left: bool) -> Option<Point> {
    let d = distance(p, q);
    let along = (d * d + r * r - s * s) / (2.0 * d);
    let across2 = r * r - along * along;
    if !across2.is_finite() || across2 < -SAME * r * r {
        return None;
    }
    let across = across2.max(0.0).sqrt() * if left { 1.0 } else { -1.0 };
    Some(on_body(p, q, [along / d, across / d]))
}

/// States of a motion, or `None` when it stops early.
pub(crate) fn full_motion(sketch: &Sketch) -> Option<Trajectory> {
    let mechanism = sketch.compile().ok()?.mechanism;
    let trajectory = analyze(&mechanism).ok()?;
    trajectory.failure.is_none().then_some(trajectory)
}

/// Four-bar linkage with given link lengths and support `a0` of the crank at
/// the origin. `tracer` is a point of the coupler as shares of its length along
/// and across it.
pub fn four_bar(
    lengths: Lengths,
    crossed: bool,
    tracer: Option<[f64; 2]>,
) -> Result<Design, SynthError> {
    lengths.check()?;
    if tracer.is_some_and(|t| t.iter().any(|v| !v.is_finite())) {
        return Err(SynthError::NotFinite);
    }
    let (start, travel) = match lengths.crank_range() {
        None => (FRAC_PI_2, TAU),
        Some([low, high]) => {
            let margin = MARGIN * (high - low);
            (low + margin, high - low - 2.0 * margin)
        }
    };
    let (a0, b0) = ([0.0, 0.0], [lengths.ground, 0.0]);
    let a = polar(lengths.crank, start);
    let b =
        meet(a, lengths.coupler, b0, lengths.rocker, !crossed).ok_or(SynthError::CannotAssemble)?;
    // A point on a joint is that joint.
    let tracer = tracer.map(|t| on_body(a, b, t));
    let near = |p: Point, q: Point| distance(p, q) < 1e-6 * lengths.coupler;
    let on_joint = tracer.and_then(|p| [(2, a), (3, b)].into_iter().find(|(_, q)| near(p, *q)));
    let linkage = FourBar {
        a0,
        a,
        b,
        b0,
        tracer: tracer.filter(|_| on_joint.is_none()),
    };
    let mut notes = vec![lengths.kind().to_string()];
    if lengths.crank_range().is_some() {
        notes.push(format!(
            "The drive swings by {:.1}°, just within its limits.",
            travel.to_degrees()
        ));
    }
    Ok(Design {
        sketch: linkage.sketch(&[Step::linear(1.0, STEPS, travel)])?,
        traced: on_joint
            .map(|(nr, _)| nr)
            .or(linkage.tracer_node())
            .or(Some(3)),
        notes,
    })
}
