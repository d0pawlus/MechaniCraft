//! Drawing tools: pointer events in model coordinates become edits.

use crate::editor::Editor;
use crate::ops::End;
use crate::sketch::{EditError, LinkShape, Sketch};

/// The active drawing tool.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Tool {
    /// Select and move.
    #[default]
    Select,
    Beam,
    Slider,
    /// Click a node to change its support.
    Support,
    /// Click a link to drive it.
    Drive,
}

/// The selected object.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Selection {
    Node(u32),
    Link(u32),
}

/// Snapping in model units; the app derives it from the zoom.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Snap {
    /// Distance at which nodes and links are hit.
    pub radius: f64,
    /// Grid spacing, or `None` for free positions.
    pub grid: Option<f64>,
}

impl Snap {
    /// Nearest grid point.
    fn to_grid(self, p: [f64; 2]) -> [f64; 2] {
        match self.grid {
            Some(g) if g > 0.0 => p.map(|v| {
                // Rounded to a nanometre: 7 * 0.05 is 0.35000000000000003.
                let snapped = ((v / g).round() * g * 1e9).round() / 1e9;
                // Avoid -0, which would be shown and saved as such.
                if snapped == 0.0 { 0.0 } else { snapped }
            }),
            _ => p,
        }
    }
}

/// A link being drawn.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Draft {
    shape: LinkShape,
    from: End,
    to: [f64; 2],
}

/// Tool, selection and unfinished gestures.
#[derive(Debug, Clone, Default)]
pub struct Canvas {
    pub tool: Tool,
    selection: Option<Selection>,
    draft: Option<Draft>,
    dragged: Option<u32>,
}

impl Canvas {
    pub fn select(&mut self, selection: Option<Selection>) {
        self.selection = selection;
    }

    /// The selected object, if it still exists in `sketch`.
    pub fn selection(&self, sketch: &Sketch) -> Option<Selection> {
        self.selection.filter(|s| match *s {
            Selection::Node(nr) => sketch.node(nr).is_some(),
            Selection::Link(nr) => sketch.link(nr).is_some(),
        })
    }

    /// Starts a drag at `p`. Returns `false` when the drag means nothing to
    /// the tool, so the caller can move the view instead.
    pub fn press(&mut self, editor: &Editor, p: [f64; 2], snap: Snap) -> bool {
        self.cancel();
        let shape = match self.tool {
            Tool::Beam => LinkShape::Beam,
            Tool::Slider => LinkShape::Slider,
            Tool::Select => {
                let node = node_at(editor.sketch(), p, snap.radius);
                if let Some(nr) = node {
                    self.selection = Some(Selection::Node(nr));
                }
                self.dragged = node;
                return node.is_some();
            }
            Tool::Support | Tool::Drive => return false,
        };
        let from = end_at(editor.sketch(), p, snap);
        self.draft = Some(Draft {
            shape,
            from,
            to: position(editor.sketch(), from).unwrap_or(p),
        });
        true
    }

    /// Continues a drag. A position the dragged node cannot take (on the other
    /// end of its own link) is skipped.
    pub fn drag(&mut self, editor: &mut Editor, p: [f64; 2], snap: Snap) {
        if let Some(draft) = &mut self.draft {
            draft.to = position(editor.sketch(), end_at(editor.sketch(), p, snap)).unwrap_or(p);
        }
        if let Some(nr) = self.dragged {
            let to = snap.to_grid(p);
            // The node stays at its last valid place.
            let _ = editor.apply_merged(("drag node", nr), |s| s.move_node(nr, to));
        }
    }

    /// Finishes a drag at `p`. A drawn link becomes selected; one that is too
    /// short is dropped.
    pub fn release(
        &mut self,
        editor: &mut Editor,
        p: [f64; 2],
        snap: Snap,
    ) -> Result<(), EditError> {
        self.drag(editor, p, snap);
        editor.end_merge();
        self.dragged = None;
        let Some(draft) = self.draft.take() else {
            return Ok(());
        };
        let to = end_at(editor.sketch(), p, snap);
        let (Some(a), Some(b)) = (
            position(editor.sketch(), draft.from),
            position(editor.sketch(), to),
        ) else {
            return Ok(());
        };
        if draft.from == to || distance(a, b) < snap.radius {
            return Ok(());
        }
        let nr = editor.apply(|s| s.add_link(draft.shape, draft.from, to))?;
        self.selection = Some(Selection::Link(nr));
        Ok(())
    }

    /// Click without a drag: selects, changes a support or adds a drive.
    pub fn click(&mut self, editor: &mut Editor, p: [f64; 2], snap: Snap) -> Result<(), EditError> {
        self.cancel();
        match self.tool {
            Tool::Select | Tool::Beam | Tool::Slider => {
                self.selection = hit(editor.sketch(), p, snap.radius);
            }
            Tool::Support => {
                let Some(nr) = node_at(editor.sketch(), p, snap.radius) else {
                    return Ok(());
                };
                self.selection = Some(Selection::Node(nr));
                let node = *editor.sketch().node(nr).ok_or(EditError::UnknownNode(nr))?;
                let (x, y) = next_support(node.fix_x, node.fix_y);
                editor.apply(|s| s.set_support(nr, x, y))?;
            }
            Tool::Drive => {
                let Some(nr) = link_at(editor.sketch(), p, snap.radius) else {
                    return Ok(());
                };
                self.selection = Some(Selection::Link(nr));
                editor.apply(|s| s.add_drive(nr))?;
            }
        }
        Ok(())
    }

    /// Drops an unfinished gesture; edits already made stay.
    pub fn cancel(&mut self) {
        self.draft = None;
        self.dragged = None;
    }

    /// Whether a link is being drawn or a node moved.
    pub fn is_busy(&self) -> bool {
        self.draft.is_some() || self.dragged.is_some()
    }

    /// Deletes the selected object; does nothing without one.
    pub fn delete_selected(&mut self, editor: &mut Editor) -> Result<(), EditError> {
        let Some(selection) = self.selection(editor.sketch()) else {
            return Ok(());
        };
        editor.apply(|s| match selection {
            Selection::Node(nr) => s.delete_node(nr),
            Selection::Link(nr) => s.delete_link(nr),
        })?;
        self.selection = None;
        Ok(())
    }

    /// The link being drawn, for painting.
    pub fn draft(&self, sketch: &Sketch) -> Option<(LinkShape, [[f64; 2]; 2])> {
        let draft = self.draft?;
        Some((draft.shape, [position(sketch, draft.from)?, draft.to]))
    }
}

/// Supports in click order: free, pinned, rolling along x, rolling along y.
fn next_support(fix_x: bool, fix_y: bool) -> (bool, bool) {
    match (fix_x, fix_y) {
        (false, false) => (true, true),
        (true, true) => (false, true),
        (false, true) => (true, false),
        (true, false) => (false, false),
    }
}

/// Object at `p`: the nearest node within `radius`, else the nearest link.
fn hit(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<Selection> {
    node_at(sketch, p, radius)
        .map(Selection::Node)
        .or_else(|| link_at(sketch, p, radius).map(Selection::Link))
}

fn node_at(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<u32> {
    nearest(
        sketch.nodes.iter().map(|n| (n.nr, distance(n.pos(), p))),
        radius,
    )
}

fn link_at(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<u32> {
    nearest(
        sketch.links.iter().filter_map(|l| {
            let [a, b] = sketch.link_ends(l.nr)?;
            Some((l.nr, distance_to_segment(p, a, b)))
        }),
        radius,
    )
}

fn nearest(items: impl Iterator<Item = (u32, f64)>, radius: f64) -> Option<u32> {
    items
        .filter(|&(_, d)| d <= radius)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(nr, _)| nr)
}

/// End of a link at `p`: a node within reach, else a grid point.
fn end_at(sketch: &Sketch, p: [f64; 2], snap: Snap) -> End {
    let grid = snap.to_grid(p);
    if let Some(nr) = node_at(sketch, p, snap.radius) {
        return End::Node(nr);
    }
    // A node sitting on the chosen grid point is meant, even when it is a bit
    // farther away; a second node on top of it would look connected.
    match sketch.nodes.iter().find(|n| n.pos() == grid) {
        Some(n) => End::Node(n.nr),
        None => End::Point(grid),
    }
}

fn position(sketch: &Sketch, end: End) -> Option<[f64; 2]> {
    match end {
        End::Node(nr) => sketch.node(nr).map(|n| n.pos()),
        End::Point(p) => Some(p),
    }
}

fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn distance_to_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let len2 = d[0] * d[0] + d[1] * d[1];
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    distance(p, [a[0] + t * d[0], a[1] + t * d[1]])
}
