//! Curves that guide a node, placed in the frames of the animation.

use mc_core::{CoordId, ElementKind, Mechanism, Path};

use crate::document::Document;

/// Steps between two points of a curve when it is drawn.
const STEPS: u32 = 16;

/// Moves `point`, given in the initial position, along with `body`.
fn carried(
    mech: &Mechanism,
    body: Option<([CoordId; 2], CoordId)>,
    q: &[f64],
    point: [f64; 2],
) -> [f64; 2] {
    let Some((origin, angle)) = body else {
        return point;
    };
    let start = |id: CoordId| mech.coords[id.0].value0;
    let (sin, cos) = (q[angle.0] - start(angle)).sin_cos();
    let d = [point[0] - start(origin[0]), point[1] - start(origin[1])];
    [
        q[origin[0].0] + cos * d[0] - sin * d[1],
        q[origin[1].0] + sin * d[0] + cos * d[1],
    ]
}

/// Points of every track of `mech` chosen by `points`, placed at coordinates
/// `q`.
fn placed<'a>(
    mech: &'a Mechanism,
    q: &'a [f64],
    points: impl Fn(&Path) -> Vec<[f64; 2]> + 'a,
) -> impl Iterator<Item = Vec<[f64; 2]>> + 'a {
    mech.elements.iter().filter_map(move |e| match &e.kind {
        ElementKind::Track { body, path, .. } => {
            let points = points(path).into_iter();
            Some(points.map(|p| carried(mech, *body, q, p)).collect())
        }
        _ => None,
    })
}

/// The points that define the tracks of `mech`, placed at coordinates `q`.
pub(crate) fn corners(mech: &Mechanism, q: &[f64]) -> Vec<[f64; 2]> {
    placed(mech, q, |path| path.points().collect())
        .flatten()
        .collect()
}

impl Document {
    /// Curves of all tracks placed in `frame`; empty for an unknown frame.
    pub fn tracks(&self, frame: usize) -> Vec<Vec<[f64; 2]>> {
        let state = self.trajectory.states.get(frame);
        state.map_or(Vec::new(), |s| {
            placed(&self.project.mechanism, &s.q, |path| path.sample(STEPS)).collect()
        })
    }
}
