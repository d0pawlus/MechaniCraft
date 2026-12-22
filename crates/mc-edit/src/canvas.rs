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
    /// Drag between two nodes to connect them with a spring.
    Spring,
    /// Drag between two nodes, or from a node to a link, to join them with
    /// gears.
    Gear,
    /// Drag from a node in the direction it can move.
    Track,
    /// Click a node to change its support.
    Support,
    /// Click a link or the rim of a wheel to drive it.
    Drive,
}

/// The selected object.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Selection {
    Node(u32),
    Link(u32),
    Connector(u32),
    Gear(u32),
    Track(u32),
}

/// What a drag draws.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DraftKind {
    Link(LinkShape),
    Spring,
    Gear,
    Track,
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
    pub fn to_grid(self, p: [f64; 2]) -> [f64; 2] {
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

/// A link or spring being drawn.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Draft {
    kind: DraftKind,
    from: End,
    to: [f64; 2],
}

/// What the Select tool moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Dragged {
    Node(u32),
    /// Point with an index of a track.
    TrackPoint(u32, usize),
}

/// Tool, selection and unfinished gestures.
#[derive(Debug, Clone, Default)]
pub struct Canvas {
    pub tool: Tool,
    selection: Option<Selection>,
    draft: Option<Draft>,
    dragged: Option<Dragged>,
    /// Node that the dragged one joins when it is dropped.
    target: Option<u32>,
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
            Selection::Connector(nr) => sketch.connector(nr).is_some(),
            Selection::Gear(nr) => sketch.gear(nr).is_some(),
            Selection::Track(nr) => sketch.track(nr).is_some(),
        })
    }

    /// Starts a drag at `p`. Returns `false` when the drag means nothing to
    /// the tool, so the caller can move the view instead.
    pub fn press(&mut self, editor: &Editor, p: [f64; 2], snap: Snap) -> bool {
        self.cancel();
        let kind = match self.tool {
            Tool::Beam => DraftKind::Link(LinkShape::Beam),
            Tool::Slider => DraftKind::Link(LinkShape::Slider),
            Tool::Spring => DraftKind::Spring,
            Tool::Gear | Tool::Track => {
                if node_at(editor.sketch(), p, snap.radius).is_none() {
                    return false;
                }
                if self.tool == Tool::Gear {
                    DraftKind::Gear
                } else {
                    DraftKind::Track
                }
            }
            Tool::Select => {
                let node = node_at(editor.sketch(), p, snap.radius);
                if let Some(nr) = node {
                    self.selection = Some(Selection::Node(nr));
                }
                self.dragged = match (node, self.selection) {
                    (Some(nr), _) => Some(Dragged::Node(nr)),
                    (None, Some(Selection::Track(nr))) => {
                        track_point_at(editor.sketch(), nr, p, snap.radius)
                            .map(|i| Dragged::TrackPoint(nr, i))
                    }
                    _ => None,
                };
                return self.dragged.is_some();
            }
            Tool::Support | Tool::Drive => return false,
        };
        let from = end_at(editor.sketch(), p, snap);
        self.draft = Some(Draft {
            kind,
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
        self.target = match self.dragged {
            Some(Dragged::Node(nr)) => join_target(editor.sketch(), nr, p, snap.radius),
            _ => None,
        };
        let target = self.target.and_then(|nr| editor.sketch().node(nr));
        let to = target.map_or(snap.to_grid(p), |n| n.pos());
        // What is dragged stays at its last valid place.
        let _ = match self.dragged {
            Some(Dragged::Node(nr)) => {
                editor.apply_merged(("drag node", nr), |s| s.move_node(nr, to))
            }
            Some(Dragged::TrackPoint(nr, i)) => {
                editor.apply_merged(("drag track", nr), |s| s.move_track_point(nr, i, to))
            }
            None => Ok(()),
        };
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
        let joined = match (self.dragged.take(), self.target.take()) {
            (Some(Dragged::Node(nr)), Some(into)) => {
                self.selection = Some(Selection::Node(into));
                editor.apply_merged(("drag node", nr), |s| s.merge_nodes(nr, into))
            }
            _ => Ok(()),
        };
        editor.end_merge();
        joined?;
        let Some(draft) = self.draft.take() else {
            return Ok(());
        };
        let to = end_at(editor.sketch(), p, snap);
        // A wheel may touch the link it rolls on, so its distance is not
        // checked.
        if draft.kind == DraftKind::Gear {
            return self.finish_gear(editor, draft.from, to, p, snap);
        }
        let (Some(a), Some(b)) = (
            position(editor.sketch(), draft.from),
            position(editor.sketch(), to),
        ) else {
            return Ok(());
        };
        if draft.from == to || distance(a, b) < snap.radius {
            return Ok(());
        }
        self.selection = Some(match draft.kind {
            DraftKind::Gear => return Ok(()),
            DraftKind::Track => match draft.from {
                End::Node(nr) => Selection::Track(editor.apply(|s| s.add_track(nr, b))?),
                End::Point(_) => return Ok(()),
            },
            DraftKind::Link(shape) => {
                Selection::Link(editor.apply(|s| s.add_link(shape, draft.from, to))?)
            }
            DraftKind::Spring => {
                Selection::Connector(editor.apply(|s| s.add_connector(draft.from, to))?)
            }
        });
        Ok(())
    }

    fn finish_gear(
        &mut self,
        editor: &mut Editor,
        from: End,
        to: End,
        p: [f64; 2],
        snap: Snap,
    ) -> Result<(), EditError> {
        if from == to {
            return Ok(());
        }
        let link = link_at(editor.sketch(), p, snap.radius);
        let nr = match (from, to, link) {
            (End::Node(a), End::Node(b), _) => editor.apply(|s| s.add_gear(a, b))?,
            (End::Node(a), _, Some(link)) => editor.apply(|s| s.add_rack(a, link))?,
            _ => return Err(EditError::GearNeedsTarget),
        };
        self.selection = Some(Selection::Gear(nr));
        Ok(())
    }

    /// Click without a drag: selects, changes a support or adds a drive.
    pub fn click(&mut self, editor: &mut Editor, p: [f64; 2], snap: Snap) -> Result<(), EditError> {
        self.cancel();
        match self.tool {
            Tool::Select | Tool::Beam | Tool::Slider | Tool::Spring | Tool::Gear | Tool::Track => {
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
                if let Some(nr) = link_at(editor.sketch(), p, snap.radius) {
                    self.selection = Some(Selection::Link(nr));
                    editor.apply(|s| s.add_drive(nr))?;
                } else if let Some((nr, wheel)) = wheel_at(editor.sketch(), p, snap.radius) {
                    self.selection = Some(Selection::Gear(nr));
                    editor.apply(|s| s.add_wheel_drive(nr, wheel))?;
                }
            }
        }
        Ok(())
    }

    /// Drops an unfinished gesture; edits already made stay.
    pub fn cancel(&mut self) {
        self.draft = None;
        self.dragged = None;
        self.target = None;
    }

    /// Position of the node that a dragged one joins when it is dropped now.
    pub fn target(&self, sketch: &Sketch) -> Option<[f64; 2]> {
        sketch.node(self.target?).map(|n| n.pos())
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
            Selection::Connector(nr) => s.delete_connector(nr),
            Selection::Gear(nr) => s.delete_gear(nr),
            Selection::Track(nr) => s.delete_track(nr),
        })?;
        self.selection = None;
        Ok(())
    }

    /// The link or spring being drawn, for painting.
    pub fn draft(&self, sketch: &Sketch) -> Option<(DraftKind, [[f64; 2]; 2])> {
        let draft = self.draft?;
        Some((draft.kind, [position(sketch, draft.from)?, draft.to]))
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

/// Object at `p`: the nearest node within `radius`, else the nearest link,
/// else the nearest connector, else the nearest rim of a wheel,
/// else the nearest track.
fn hit(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<Selection> {
    node_at(sketch, p, radius)
        .map(Selection::Node)
        .or_else(|| link_at(sketch, p, radius).map(Selection::Link))
        .or_else(|| connector_at(sketch, p, radius).map(Selection::Connector))
        .or_else(|| gear_at(sketch, p, radius).map(Selection::Gear))
        .or_else(|| track_at(sketch, p, radius).map(Selection::Track))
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

fn connector_at(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<u32> {
    nearest(
        sketch.connectors.iter().filter_map(|c| {
            let [a, b] = sketch.connector_ends(c.nr)?;
            Some((c.nr, distance_to_segment(p, a, b)))
        }),
        radius,
    )
}

fn gear_at(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<u32> {
    wheel_at(sketch, p, radius).map(|(nr, _)| nr)
}

/// Gear with a rim at `p`, and the index of that wheel.
fn wheel_at(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<(u32, usize)> {
    nearest(
        sketch.gears.iter().flat_map(|g| {
            let circles = sketch.gear_circles(g.nr).into_iter().enumerate();
            circles.map(move |(i, (c, r))| ((g.nr, i), (distance(c, p) - r).abs()))
        }),
        radius,
    )
}

/// Node near `p` that node `nr` can be joined with.
fn join_target(sketch: &Sketch, nr: u32, p: [f64; 2], radius: f64) -> Option<u32> {
    let others = sketch.nodes.iter().filter(|n| n.nr != nr);
    let free = others.filter(|n| !sketch.are_joined(nr, n.nr));
    nearest(free.map(|n| (n.nr, distance(n.pos(), p))), radius)
}

fn track_at(sketch: &Sketch, p: [f64; 2], radius: f64) -> Option<u32> {
    let distance = |nr| {
        let curve = sketch.track_curve(nr);
        let parts = curve.windows(2).map(|w| distance_to_segment(p, w[0], w[1]));
        parts.fold(f64::INFINITY, f64::min)
    };
    nearest(sketch.tracks.iter().map(|t| (t.nr, distance(t.nr))), radius)
}

/// Index of the point of track `nr` at `p`.
fn track_point_at(sketch: &Sketch, nr: u32, p: [f64; 2], radius: f64) -> Option<usize> {
    let points = sketch.track_points(nr).into_iter().enumerate();
    points
        .map(|(i, q)| (i, distance(p, q)))
        .filter(|&(_, d)| d <= radius)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

fn nearest<T>(items: impl Iterator<Item = (T, f64)>, radius: f64) -> Option<T> {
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
