//! A linkage that carries a body through three positions.

use std::f64::consts::TAU;

use mc_edit::{Sketch, Step};

use crate::four_bar::{FourBar, STEPS, full_motion};
use crate::vector::{Point, add, circle_center, direction, distance, rotate, sub};
use crate::{Design, SynthError};

/// Error of a position, relative to the size of the linkage, that is rounding.
const REACHED: f64 = 1e-6;

/// Position of a body: one of its points and its direction in radians.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub at: Point,
    pub angle: f64,
}

impl Pose {
    fn place(&self, local: Point) -> Point {
        add(self.at, rotate(local, self.angle))
    }

    fn local(&self, point: Point) -> Point {
        rotate(sub(point, self.at), -self.angle)
    }
}

/// The two joints that are chosen; the others follow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Pivots {
    /// Joints on the body, where they are in the first position.
    Moving([Point; 2]),
    /// Joints on the ground.
    Ground([Point; 2]),
}

/// Four-bar linkage whose coupler passes through three positions. The path of
/// the point given by the positions is of interest.
pub fn three_positions(poses: [Pose; 3], pivots: Pivots) -> Result<Design, SynthError> {
    let (Pivots::Moving(given) | Pivots::Ground(given)) = pivots;
    let numbers = poses.iter().flat_map(|p| [p.at[0], p.at[1], p.angle]);
    let given_numbers = given.iter().flatten().copied();
    if !numbers.chain(given_numbers).all(f64::is_finite) {
        return Err(SynthError::NotFinite);
    }
    const NAMES: [&str; 2] = ["A", "B"];
    let mut arms = [[[0.0; 2]; 2]; 2];
    for ((arm, &pivot), name) in arms.iter_mut().zip(&given).zip(NAMES) {
        *arm = match pivots {
            Pivots::Moving(_) => {
                let local = poses[0].local(pivot);
                let circle = poses.map(|p| p.place(local));
                [
                    circle_center(circle).ok_or(SynthError::OnALine(name))?,
                    pivot,
                ]
            }
            // Seen from the body, the ground moves around the joint.
            Pivots::Ground(_) => {
                let circle = poses.map(|p| p.local(pivot));
                let local = circle_center(circle).ok_or(SynthError::OnALine(name))?;
                [pivot, poses[0].place(local)]
            }
        };
    }
    // Either arm can be driven; take the one that reaches more positions.
    let designs = [[0, 1], [1, 0]].map(|[crank, rocker]| {
        let linkage = FourBar {
            a0: arms[crank][0],
            a: arms[crank][1],
            b: arms[rocker][1],
            b0: arms[rocker][0],
            tracer: Some(poses[0].at),
        };
        drive_through(&linkage, poses)
    });
    let [first, second] = designs;
    match (first, second) {
        (Ok(a), Ok(b)) => Ok(if b.notes.len() < a.notes.len() { b } else { a }),
        (Ok(design), Err(_)) | (Err(_), Ok(design)) => Ok(design),
        (Err(err), Err(_)) => Err(err),
    }
}

fn drive_through(linkage: &FourBar, poses: [Pose; 3]) -> Result<Design, SynthError> {
    let local = poses[0].local(linkage.a);
    let angles = poses.map(|p| direction(linkage.a0, p.place(local)));
    let [first, second] = turns(angles);
    let size = {
        let l = linkage.lengths();
        l.ground.max(l.crank).max(l.coupler).max(l.rocker)
    };
    let mut linkage = *linkage;
    // The point may be one of the joints.
    let mut traced = linkage.tracer_node();
    if let Some(p) = linkage.tracer {
        for (nr, joint) in [(2, linkage.a), (3, linkage.b)] {
            if distance(p, joint) < REACHED * size {
                linkage.tracer = None;
                traced = Some(nr);
            }
        }
    }
    let sketch = linkage.sketch(&[Step::linear(1.0, STEPS, second)])?;
    let missed = missed(&linkage, [first, second], poses, size)?;
    let notes = missed
        .into_iter()
        .map(|i| format!("Position {} is not reached: choose other joints.", i + 1));
    Ok(Design {
        sketch,
        traced,
        notes: notes.collect(),
    })
}

/// Turns of the crank from the first angle to the others, in the direction in
/// which the second one comes before the third.
pub(crate) fn turns([a, b, c]: [f64; 3]) -> [f64; 2] {
    let turns = [(b - a).rem_euclid(TAU), (c - a).rem_euclid(TAU)];
    if turns[0] <= turns[1] {
        turns
    } else {
        turns.map(|t| t - TAU)
    }
}

/// Motion in two parts, which has a state exactly at the end of each.
pub(crate) fn in_two_parts([first, second]: [f64; 2]) -> [Step; 2] {
    [
        Step::linear(0.5, STEPS / 2, first),
        Step::linear(0.5, STEPS / 2, second - first),
    ]
}

/// Positions of the nodes of `sketch` at the end of both parts of its motion.
pub(crate) fn at_part_ends(sketch: &Sketch, nodes: [u32; 2]) -> Option<[[Point; 2]; 2]> {
    let mechanism = sketch.compile().ok()?.mechanism;
    let trajectory = full_motion(sketch)?;
    let middle = STEPS as usize / 2;
    let state = |i: usize| {
        let q = &trajectory.states.get(i)?.q;
        let point = |nr| mechanism.node(nr).map(|(x, y)| [q[x.0], q[y.0]]);
        Some([point(nodes[0])?, point(nodes[1])?])
    };
    Some([state(middle)?, state(2 * middle)?])
}

/// Indices of the poses that the coupler misses.
fn missed(
    linkage: &FourBar,
    turns: [f64; 2],
    poses: [Pose; 3],
    size: f64,
) -> Result<Vec<usize>, SynthError> {
    if turns.iter().any(|t| t.abs() < 1e-12) || turns[0] == turns[1] {
        return Ok(vec![1, 2]);
    }
    let check = linkage.sketch(&in_two_parts(turns))?;
    let Some(reached) = at_part_ends(&check, [2, 3]) else {
        return Ok(vec![1, 2]);
    };
    let joints = [linkage.a, linkage.b].map(|p| poses[0].local(p));
    let off = |i: usize| {
        let wanted = joints.map(|p| poses[i].place(p));
        let error =
            distance(reached[i - 1][0], wanted[0]).max(distance(reached[i - 1][1], wanted[1]));
        error > REACHED * size
    };
    Ok([1, 2].into_iter().filter(|&i| off(i)).collect())
}
