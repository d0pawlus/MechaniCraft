//! Curves of a [`Sketch`] that guide a node.

use mc_core::{Element, ElementKind, Mechanism, MechanismBuilder, Path};
use serde::{Deserialize, Serialize};

use crate::sketch::{EditError, Sketch, number};

/// Smooth curve through some points, the guided node and more points.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Track {
    pub nr: u32,
    /// The node that moves along the curve.
    pub node: u32,
    /// Link that carries the curve; `None` for the ground.
    pub body: Option<u32>,
    /// Points from the start of the curve to the node, in the drawn position.
    pub before: Vec<[f64; 2]>,
    /// Points from the node to the end of the curve.
    pub after: Vec<[f64; 2]>,
    /// Whether the curve returns from its last point to the first one.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub closed: bool,
}

impl Sketch {
    pub fn track(&self, nr: u32) -> Option<&Track> {
        self.tracks.iter().find(|t| t.nr == nr)
    }

    /// All points of track `nr` in order, the guided node included.
    pub fn track_points(&self, nr: u32) -> Vec<[f64; 2]> {
        let points = self.track(nr).and_then(|t| {
            let node = self.node(t.node)?.pos();
            let before = t.before.iter().copied();
            Some(before.chain([node]).chain(t.after.iter().copied()))
        });
        points.map_or(Vec::new(), Iterator::collect)
    }

    /// Positions along track `nr` for drawing.
    pub fn track_curve(&self, nr: u32) -> Vec<[f64; 2]> {
        const STEPS: u32 = 16;
        self.track_path(nr).map_or(Vec::new(), |p| p.sample(STEPS))
    }

    fn track_path(&self, nr: u32) -> Option<Path> {
        let points = self.track_points(nr);
        let path = if self.track(nr)?.closed {
            Path::closed(&points)
        } else {
            Path::new(&points)
        };
        path.ok()
    }

    pub(crate) fn build_tracks(&self, b: &mut MechanismBuilder) -> Result<(), EditError> {
        for t in &self.tracks {
            self.node(t.node).ok_or(EditError::UnknownNode(t.node))?;
            let body = match t.body {
                Some(nr) => {
                    let link = self.link(nr).ok_or(EditError::UnknownLink(nr))?;
                    Some((link.nodes[0], link.angles[0]))
                }
                None => None,
            };
            let points = self.track_points(t.nr);
            if t.closed {
                b.closed_track(t.nr, t.node, body, points);
            } else {
                b.track(t.nr, t.node, body, points);
            }
        }
        Ok(())
    }

    /// Track with the same motion as element `e` of a mechanism. A node that
    /// is not one of the points becomes one.
    pub(crate) fn track_from_element(mech: &Mechanism, e: &Element) -> Option<Track> {
        let ElementKind::Track { p, body, s, path } = &e.kind else {
            return None;
        };
        let body = match body {
            Some((q, angle)) => Some(mech.elements.iter().find_map(|l| match &l.kind {
                ElementKind::Beam { p, a, .. } | ElementKind::Slider { p, a, .. }
                    if p == q && a == angle =>
                {
                    Some(l.nr)
                }
                _ => None,
            })?),
            None => None,
        };
        let at = mech.coords[s.0].value0;
        let same = 1e-9 * path.end();
        let mut before = Vec::new();
        let mut after = Vec::new();
        for point in path.points() {
            let (s, _) = path.closest(point);
            if s < at - same {
                before.push(point);
            } else if s > at + same {
                after.push(point);
            }
        }
        Some(Track {
            nr: e.nr,
            node: number(mech, p[0]),
            body,
            before,
            after,
            closed: path.is_closed(),
        })
    }

    /// Adds a straight track fixed to the ground. It runs from the node to
    /// `to` and as far in the other direction.
    pub fn add_track(&mut self, node: u32, to: [f64; 2]) -> Result<u32, EditError> {
        let [x, y] = self.node(node).ok_or(EditError::UnknownNode(node))?.pos();
        let nr = self.free_element_nr();
        self.tracks.push(Track {
            nr,
            node,
            body: None,
            before: vec![[2.0 * x - to[0], 2.0 * y - to[1]]],
            after: vec![to],
            closed: false,
        });
        Ok(nr)
    }

    /// Changes track `nr` in place.
    pub fn edit_track(&mut self, nr: u32, f: impl FnOnce(&mut Track)) -> Result<(), EditError> {
        self.tracks
            .iter_mut()
            .find(|t| t.nr == nr)
            .map(f)
            .ok_or(EditError::UnknownTrack(nr))
    }

    /// Moves point `index` of [`Sketch::track_points`]; the point of the
    /// guided node moves that node.
    pub fn move_track_point(
        &mut self,
        nr: u32,
        index: usize,
        to: [f64; 2],
    ) -> Result<(), EditError> {
        let track = self.track(nr).ok_or(EditError::UnknownTrack(nr))?;
        let (node, first) = (track.node, track.before.len());
        if index == first {
            return self.move_node(node, to);
        }
        let mut found = false;
        self.edit_track(nr, |t| {
            let point = match index.checked_sub(first + 1) {
                Some(i) => t.after.get_mut(i),
                None => t.before.get_mut(index),
            };
            if let Some(p) = point {
                *p = to;
                found = true;
            }
        })?;
        found.then_some(()).ok_or(EditError::UnknownTrack(nr))
    }

    /// Closes track `nr` to a loop, or opens it. A straight track becomes a
    /// round loop from the node to the end of the track and back.
    pub fn set_track_closed(&mut self, nr: u32, closed: bool) -> Result<(), EditError> {
        let points = self.track_points(nr);
        let track = self.track(nr).ok_or(EditError::UnknownTrack(nr))?;
        // The end away from the node, which can be the last point itself.
        let end = if track.after.is_empty() {
            points.first()
        } else {
            points.last()
        };
        let (Some(&[x, y]), Some(&[ex, ey])) = (points.get(track.before.len()), end) else {
            return Err(EditError::UnknownTrack(nr));
        };
        // Twice the area inside the polygon.
        let next = points.iter().cycle().skip(1);
        let area = points
            .iter()
            .zip(next)
            .map(|(p, q)| p[0] * q[1] - p[1] * q[0]);
        let size = (ex - x).hypot(ey - y);
        let flat = points.len() < 3 || area.sum::<f64>().abs() < 1e-3 * size * size;
        self.edit_track(nr, |t| {
            t.closed = closed;
            if closed && flat {
                let (mx, my) = (0.5 * (x + ex), 0.5 * (y + ey));
                let (sx, sy) = (0.5 * (y - ey), 0.5 * (ex - x));
                t.before.clear();
                t.after = vec![[mx - sx, my - sy], [ex, ey], [mx + sx, my + sy]];
            }
        })
    }

    /// Continues track `nr` straight by one point, at its end or its start. A
    /// closed track gets a point halfway between the last and the first one.
    pub fn extend_track(&mut self, nr: u32, at_end: bool) -> Result<(), EditError> {
        if let Some(path) = self.track_path(nr).filter(Path::is_closed) {
            let last = self.track_points(nr).last().copied().unwrap_or_default();
            let new = path.eval(0.5 * (path.closest(last).0 + path.end()))[0];
            return self.edit_track(nr, |t| t.after.push(new));
        }
        let mut points = self.track_points(nr);
        if !at_end {
            points.reverse();
        }
        let &[.., p, q] = points.as_slice() else {
            return Err(EditError::UnknownTrack(nr));
        };
        let new = [2.0 * q[0] - p[0], 2.0 * q[1] - p[1]];
        self.edit_track(nr, |t| {
            if at_end {
                t.after.push(new);
            } else {
                t.before.insert(0, new);
            }
        })
    }

    /// Removes point `index` of [`Sketch::track_points`]; the guided node
    /// stays.
    pub fn remove_track_point(&mut self, nr: u32, index: usize) -> Result<(), EditError> {
        self.edit_track(nr, |t| {
            let first = t.before.len();
            match index.checked_sub(first + 1) {
                Some(i) if i < t.after.len() => {
                    t.after.remove(i);
                }
                None if index < first => {
                    t.before.remove(index);
                }
                _ => {}
            }
        })
    }

    pub fn delete_track(&mut self, nr: u32) -> Result<(), EditError> {
        self.track(nr).ok_or(EditError::UnknownTrack(nr))?;
        self.tracks.retain(|t| t.nr != nr);
        Ok(())
    }

    /// Tracks that guide node `nr`.
    pub fn tracks_of_node(&self, nr: u32) -> Vec<u32> {
        let here = self.tracks.iter().filter(|t| t.node == nr);
        here.map(|t| t.nr).collect()
    }

    /// Tracks carried by link `nr`.
    pub fn tracks_on_link(&self, nr: u32) -> Vec<u32> {
        let here = self.tracks.iter().filter(|t| t.body == Some(nr));
        here.map(|t| t.nr).collect()
    }
}
