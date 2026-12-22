//! Beams from the lines of a drawing.

use crate::ops::End;
use crate::sketch::{EditError, LinkShape, Sketch};

/// Ends closer than this, relative to the size of the drawing, are one node.
const TOUCHING: f64 = 1e-4;
/// Most lines that become beams. Larger drawings are not mechanisms, and
/// solving them would take minutes.
pub const MAX_LINES: usize = 500;

impl Sketch {
    /// Sketch with a beam for every line. Ends that touch are joined; lines
    /// without a length and repeated lines are left out.
    pub fn from_lines(lines: &[[[f64; 2]; 2]]) -> Result<Self, EditError> {
        if lines.len() > MAX_LINES {
            return Err(EditError::TooManyLines);
        }
        let mut sketch = Self::default();
        let points = || lines.iter().flatten();
        let span = |axis: usize| {
            let values = points().map(|p| p[axis]);
            values.clone().fold(f64::MIN, f64::max) - values.fold(f64::MAX, f64::min)
        };
        let near = TOUCHING * span(0).max(span(1));
        for ends in lines {
            let [from, to] = ends.map(|p| {
                let mut nodes = sketch.nodes.iter();
                let node = nodes.find(|n| (n.x - p[0]).hypot(n.y - p[1]) <= near);
                node.map_or(End::Point(p), |n| End::Node(n.nr))
            });
            let length = (ends[1][0] - ends[0][0]).hypot(ends[1][1] - ends[0][1]);
            if length <= near || sketch.has_beam(from, to) {
                continue;
            }
            sketch.add_link(LinkShape::Beam, from, to)?;
        }
        Ok(sketch)
    }

    fn has_beam(&self, from: End, to: End) -> bool {
        let (End::Node(a), End::Node(b)) = (from, to) else {
            return false;
        };
        // Both ends can be near the same node.
        let mut links = self.links.iter();
        a == b || links.any(|l| l.nodes == [a, b] || l.nodes == [b, a])
    }
}
