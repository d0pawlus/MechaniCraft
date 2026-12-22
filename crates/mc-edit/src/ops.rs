//! Edits of a [`Sketch`] that keep links, angles, drives and loads consistent.

use std::collections::HashSet;
use std::f64::consts::{PI, TAU};

use mc_motion::{MotionFile, parse_motion_file};

use crate::connector::Between;
use crate::gear::Mesh;
use crate::sketch::{Angle, Coupling, EditError, Input, Law, Link, LinkShape, Node, Sketch, Step};

/// Angle numbers start here, above the usual node numbers (as in SAM).
const FIRST_ANGLE: u32 = 1001;
/// Motion of the first drive: one turn in one second.
const DEFAULT_DURATION: f64 = 1.0;
const DEFAULT_STEPS: u32 = 120;
const DEFAULT_TURN: f64 = TAU;
/// Travel of a new length drive as a fraction of the slider length.
const DEFAULT_STROKE: f64 = 0.1;

/// Where a new link ends: at an existing node or at a new one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum End {
    Node(u32),
    Point([f64; 2]),
}

/// What a drive moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveKind {
    /// An angle; travel is in radians.
    Rotation,
    /// The length of the link; travel is in metres.
    Length,
}

/// A drive acting on a link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Drive {
    /// Element that carries the motion.
    pub element: u32,
    pub kind: DriveKind,
}

impl Sketch {
    /// Adds a link and returns its number.
    pub fn add_link(&mut self, shape: LinkShape, from: End, to: End) -> Result<u32, EditError> {
        let nodes = [self.end_node(from)?, self.end_node(to)?];
        let value = self.line_angle(nodes);
        let angles = [self.add_angle(value, false), self.add_angle(value, false)];
        let nr = self.free_element_nr();
        self.links.push(Link {
            nr,
            shape,
            nodes,
            angles,
            mass: 0.0,
            cog: shape.default_cog(),
            inertia: 0.0,
        });
        Ok(nr)
    }

    /// Moves a node. Angles of its links turn with them, so that plotted
    /// angles stay meaningful; angles shared by several links are left alone.
    pub fn move_node(&mut self, nr: u32, to: [f64; 2]) -> Result<(), EditError> {
        let touching: Vec<Link> = self
            .links
            .iter()
            .filter(|l| l.nodes.contains(&nr))
            .copied()
            .collect();
        let before: Vec<f64> = touching.iter().map(|l| self.line_angle(l.nodes)).collect();
        let node = self.node_mut(nr)?;
        [node.x, node.y] = to;
        for (link, old) in touching.iter().zip(before) {
            let turn = wrap(self.line_angle(link.nodes) - old);
            for angle_nr in own_angles(&self.links, link) {
                if let Some(a) = self.angles.iter_mut().find(|a| a.nr == angle_nr) {
                    a.value += turn;
                }
            }
        }
        Ok(())
    }

    /// The end of link `nr` that moves when its length or direction is typed:
    /// the second one, unless only the first one is free.
    pub fn free_end(&self, nr: u32) -> Option<usize> {
        let link = self.link(nr)?;
        let held = link
            .nodes
            .map(|n| self.node(n).is_some_and(|n| n.fix_x || n.fix_y));
        Some(usize::from(held != [false, true]))
    }

    /// Gives link `nr` a length and a direction by moving its
    /// [free end](Self::free_end).
    pub fn set_link_line(&mut self, nr: u32, length: f64, angle: f64) -> Result<(), EditError> {
        let link = *self.link(nr).ok_or(EditError::UnknownLink(nr))?;
        let [p, q] = self.link_ends(nr).ok_or(EditError::UnknownLink(nr))?;
        if length.is_nan() || length <= 0.0 {
            return Err(EditError::BadLength(nr));
        }
        let d = [length * angle.cos(), length * angle.sin()];
        if self.free_end(nr) == Some(0) {
            self.move_node(link.nodes[0], [q[0] - d[0], q[1] - d[1]])
        } else {
            self.move_node(link.nodes[1], [p[0] + d[0], p[1] + d[1]])
        }
    }

    /// Fixes or releases a node in x and y.
    pub fn set_support(&mut self, nr: u32, fix_x: bool, fix_y: bool) -> Result<(), EditError> {
        let node = self.node_mut(nr)?;
        (node.fix_x, node.fix_y) = (fix_x, fix_y);
        Ok(())
    }

    /// The drive acting on link `nr`: on its length, or on one of its angles.
    pub fn drive_of(&self, nr: u32) -> Option<Drive> {
        let link = self.link(nr)?;
        self.inputs.iter().find_map(|input| {
            if input.element == nr {
                return Some(Drive {
                    element: nr,
                    kind: DriveKind::Length,
                });
            }
            self.couplings
                .iter()
                .find(|c| c.nr == input.element)
                .filter(|c| c.angles.iter().any(|a| link.angles.contains(a)))
                .map(|c| Drive {
                    element: c.nr,
                    kind: DriveKind::Rotation,
                })
        })
    }

    /// Drives a link: a slider by its length, a beam by its angle against the
    /// ground at an end supported in x and y.
    pub fn add_drive(&mut self, nr: u32) -> Result<Drive, EditError> {
        let link = *self.link(nr).ok_or(EditError::UnknownLink(nr))?;
        if self.drive_of(nr).is_some() {
            return Err(EditError::AlreadyDriven(nr));
        }
        if link.shape == LinkShape::Beam {
            let end = self
                .fixed_end(&link)
                .ok_or(EditError::DriveNeedsGround(nr))?;
            return Ok(self.drive_angle(link.angles[end]));
        }
        let [p, q] = self.link_ends(nr).ok_or(EditError::UnknownLink(nr))?;
        let length = (q[0] - p[0]).hypot(q[1] - p[1]);
        self.add_motion(nr, DEFAULT_STROKE * length);
        Ok(Drive {
            element: nr,
            kind: DriveKind::Length,
        })
    }

    /// Turns angle `angle` once against the ground.
    pub(crate) fn drive_angle(&mut self, angle: u32) -> Drive {
        let ground = self.add_angle(0.0, true);
        let element = self.free_element_nr();
        self.couplings.push(Coupling {
            nr: element,
            motor: true,
            angles: [ground, angle],
            fixed: false,
        });
        self.add_motion(element, DEFAULT_TURN);
        Drive {
            element,
            kind: DriveKind::Rotation,
        }
    }

    fn add_motion(&mut self, element: u32, travel: f64) {
        let motion = self.new_motion(travel);
        self.inputs.push(Input { element, motion });
    }

    /// Constant-velocity motion over `travel` on the time grid of the existing
    /// drives: the solver needs the same grid for all of them.
    fn new_motion(&self, travel: f64) -> Vec<Step> {
        let Some(other) = self.inputs.first() else {
            return vec![Step::linear(DEFAULT_DURATION, DEFAULT_STEPS, travel)];
        };
        let total: f64 = other.motion.iter().map(|s| s.duration).sum();
        other
            .motion
            .iter()
            .map(|s| Step::linear(s.duration, s.steps, travel * s.duration / total))
            .collect()
    }

    /// Removes the drive of link `nr` together with its motor.
    pub fn remove_drive(&mut self, nr: u32) -> Result<(), EditError> {
        let drive = self.drive_of(nr).ok_or(EditError::NotDriven(nr))?;
        self.remove_motion(drive);
        Ok(())
    }

    /// Removes `drive` together with its motor.
    pub fn remove_motion(&mut self, drive: Drive) {
        self.inputs.retain(|i| i.element != drive.element);
        self.couplings
            .retain(|c| !(c.motor && c.nr == drive.element));
        self.prune();
    }

    /// Changes segment `index` of the motion of `element`. Duration and step
    /// count apply to all drives, because they share one time grid.
    pub fn set_step(&mut self, element: u32, index: usize, step: Step) -> Result<(), EditError> {
        for input in &mut self.inputs {
            let own = input.element == element;
            match input.motion.get_mut(index) {
                Some(s) => {
                    s.duration = step.duration;
                    s.steps = step.steps;
                    if own {
                        s.travel = step.travel;
                        s.law = step.law.clone();
                    }
                }
                None if own => return Err(EditError::BadMotion(element)),
                None => {}
            }
        }
        Ok(())
    }

    /// Adds a part at the end of the motion of every drive, because they share
    /// one time grid. It holds still until it gets a travel.
    pub fn add_part(&mut self) -> Result<(), EditError> {
        self.check_even_parts()?;
        for input in &mut self.inputs {
            if let Some(last) = input.motion.last() {
                let part = Step::linear(last.duration, last.steps, 0.0);
                input.motion.push(part);
            }
        }
        Ok(())
    }

    /// Removes part `index` of the motion of every drive.
    pub fn remove_part(&mut self, index: usize) -> Result<(), EditError> {
        self.check_even_parts()?;
        for input in &mut self.inputs {
            if input.motion.len() < 2 {
                return Err(EditError::LastPart);
            }
            if index < input.motion.len() {
                input.motion.remove(index);
            }
        }
        Ok(())
    }

    /// Imported drives may share a time grid without sharing its division.
    fn check_even_parts(&self) -> Result<(), EditError> {
        let timing = |i: &Input| -> Vec<(f64, u32)> {
            i.motion.iter().map(|s| (s.duration, s.steps)).collect()
        };
        let mut all = self.inputs.iter().map(timing);
        let first = all.next();
        if all.all(|t| Some(&t) == first.as_ref()) {
            Ok(())
        } else {
            Err(EditError::UnevenParts)
        }
    }

    /// Makes part `index` of the motion of `element` follow a motion file with
    /// the columns `t u` or `t u v a` in SI units. The duration of the file
    /// applies to all drives.
    pub fn load_motion(&mut self, element: u32, index: usize, text: &str) -> Result<(), EditError> {
        let file = parse_motion_file(text).map_err(|why| EditError::BadCurve { element, why })?;
        let old = self
            .inputs
            .iter()
            .find(|i| i.element == element)
            .and_then(|i| i.motion.get(index))
            .ok_or(EditError::BadMotion(element))?;
        // Checked by the parser: at least two rows.
        let length = |first: f64, last: f64| last - first;
        let (duration, law) = match file {
            MotionFile::Positions(p) => (length(p[0][0], p[p.len() - 1][0]), Law::Spline(p)),
            MotionFile::Full(p) => (length(p[0][0], p[p.len() - 1][0]), Law::Table(p)),
        };
        let step = Step {
            duration,
            steps: old.steps,
            travel: 1.0,
            law,
        };
        self.set_step(element, index, step)
    }

    /// Links that share a node with link `nr`, as `(node, link)`.
    pub fn neighbours(&self, nr: u32) -> Vec<(u32, u32)> {
        let Some(link) = self.link(nr) else {
            return Vec::new();
        };
        link.nodes
            .iter()
            .flat_map(|&node| {
                self.links
                    .iter()
                    .filter(move |l| l.nr != nr && l.nodes.contains(&node))
                    .map(move |l| (node, l.nr))
            })
            .collect()
    }

    /// Whether two links are joined rigidly: by a fixed hinge or a shared angle.
    pub fn is_welded(&self, a: u32, b: u32) -> bool {
        let (Some(a), Some(b)) = (self.link(a), self.link(b)) else {
            return false;
        };
        a.angles.iter().any(|x| b.angles.contains(x)) || self.weld_between(a, b).is_some()
    }

    fn weld_between(&self, a: &Link, b: &Link) -> Option<u32> {
        self.couplings
            .iter()
            .find(|c| {
                let [x, y] = c.angles;
                c.fixed
                    && !self.inputs.iter().any(|i| i.element == c.nr)
                    && ((a.angles.contains(&x) && b.angles.contains(&y))
                        || (a.angles.contains(&y) && b.angles.contains(&x)))
            })
            .map(|c| c.nr)
    }

    /// Joins two links rigidly at their common node, or makes the joint turn.
    pub fn set_welded(&mut self, a: u32, b: u32, welded: bool) -> Result<(), EditError> {
        let la = *self.link(a).ok_or(EditError::UnknownLink(a))?;
        let lb = *self.link(b).ok_or(EditError::UnknownLink(b))?;
        if self.is_welded(a, b) == welded {
            return Ok(());
        }
        if welded {
            let [i, j] = la.meets(&lb).ok_or(EditError::NotAdjacent(a, b))?;
            let nr = self.free_element_nr();
            self.couplings.push(Coupling {
                nr,
                motor: false,
                angles: [la.angles[i], lb.angles[j]],
                fixed: true,
            });
            return Ok(());
        }
        while let Some(nr) = self.weld_between(&la, &lb) {
            self.couplings.retain(|c| c.nr != nr);
        }
        // Imported files may join links by a common angle: give `b` its own.
        for i in 0..2 {
            if la.angles.contains(&lb.angles[i]) {
                let value = self.line_angle(lb.nodes);
                let own = self.add_angle(value, false);
                if let Some(l) = self.links.iter_mut().find(|l| l.nr == b) {
                    l.angles[i] = own;
                }
            }
        }
        self.prune();
        Ok(())
    }

    /// Whether the direction of link `nr` is held constant.
    pub fn is_direction_fixed(&self, nr: u32) -> bool {
        self.link(nr).is_some_and(|l| {
            self.angles
                .iter()
                .any(|a| a.fixed && l.angles.contains(&a.nr))
        })
    }

    /// Holds the direction of link `nr` constant, or lets it turn.
    pub fn set_direction_fixed(&mut self, nr: u32, fixed: bool) -> Result<(), EditError> {
        let link = *self.link(nr).ok_or(EditError::UnknownLink(nr))?;
        for a in &mut self.angles {
            // One fixed end is enough: both ends follow the link line.
            if a.nr == link.angles[0] || (!fixed && a.nr == link.angles[1]) {
                a.fixed = fixed;
            }
        }
        Ok(())
    }

    /// Deletes a link with its drive, joints and end nodes that would be left
    /// loose. Nodes supported in x and y stay.
    pub fn delete_link(&mut self, nr: u32) -> Result<(), EditError> {
        let link = *self.link(nr).ok_or(EditError::UnknownLink(nr))?;
        self.links.retain(|l| l.nr != nr);
        let dead: Vec<u32> = link
            .angles
            .into_iter()
            .filter(|a| !self.links.iter().any(|l| l.angles.contains(a)))
            .collect();
        self.couplings
            .retain(|c| !c.angles.iter().any(|a| dead.contains(a)));
        self.torques.retain(|t| !dead.contains(&t.angle));
        self.connectors.retain(|c| match c.between {
            Between::Angles(angles) => !angles.iter().any(|a| dead.contains(a)),
            Between::Nodes(_) => true,
        });
        self.gears.retain(|g| {
            let on_link = matches!(g.mesh, Mesh::Rack { link } if link == nr);
            !on_link && !g.wheels().iter().any(|w| dead.contains(&w.angle))
        });
        self.tracks.retain(|t| t.body != Some(nr));
        self.remove_loose(&link.nodes);
        self.prune();
        Ok(())
    }

    /// Removes those of `nodes` that no link holds and that are not supported
    /// in x and y, with their loads and connectors.
    pub(crate) fn remove_loose(&mut self, nodes: &[u32]) {
        for &node in nodes {
            let linked = self.links.iter().any(|l| l.nodes.contains(&node));
            let pinned = self.node(node).is_some_and(|n| n.fix_x && n.fix_y);
            if !linked && !pinned {
                self.remove_node(node);
            }
        }
    }

    /// Deletes a node, its links, and the forces on it or depending on it.
    pub fn delete_node(&mut self, nr: u32) -> Result<(), EditError> {
        self.node(nr).ok_or(EditError::UnknownNode(nr))?;
        while let Some(link) = self.links.iter().find(|l| l.nodes.contains(&nr)) {
            self.delete_link(link.nr)?;
        }
        self.remove_node(nr);
        self.prune();
        Ok(())
    }

    fn remove_node(&mut self, nr: u32) {
        self.nodes.retain(|n| n.nr != nr);
        self.forces
            .retain(|f| f.node != nr && f.by.node() != Some(nr));
        self.torques.retain(|t| t.by.node() != Some(nr));
        self.tracks.retain(|t| t.node != nr);
        self.study.remove_node(nr);
        self.gears
            .retain(|g| !g.wheels().iter().any(|w| w.node == nr));
        self.connectors.retain(|c| match c.between {
            Between::Nodes(nodes) => !nodes.contains(&nr),
            Between::Angles(_) => true,
        });
    }

    /// Drops motions of missing elements and angles nothing refers to.
    pub(crate) fn prune(&mut self) {
        let elements: HashSet<u32> = self.element_nrs().collect();
        self.inputs.retain(|i| elements.contains(&i.element));
        let used: HashSet<u32> = self
            .links
            .iter()
            .flat_map(|l| l.angles)
            .chain(self.couplings.iter().flat_map(|c| c.angles))
            .chain(
                self.connectors
                    .iter()
                    .filter_map(|c| match c.between {
                        Between::Angles(angles) => Some(angles),
                        Between::Nodes(_) => None,
                    })
                    .flatten(),
            )
            .chain(self.gears.iter().flat_map(|g| g.wheels()).map(|w| w.angle))
            .collect();
        self.angles.retain(|a| used.contains(&a.nr));
    }

    /// Changes link `nr` in place.
    pub fn edit_link(&mut self, nr: u32, f: impl FnOnce(&mut Link)) -> Result<(), EditError> {
        self.links
            .iter_mut()
            .find(|l| l.nr == nr)
            .map(f)
            .ok_or(EditError::UnknownLink(nr))
    }

    /// Changes the mass of node `nr`.
    pub fn set_node_mass(&mut self, nr: u32, mass: f64) -> Result<(), EditError> {
        self.node_mut(nr)?.mass = mass;
        Ok(())
    }

    pub(crate) fn node_mut(&mut self, nr: u32) -> Result<&mut Node, EditError> {
        self.nodes
            .iter_mut()
            .find(|n| n.nr == nr)
            .ok_or(EditError::UnknownNode(nr))
    }

    pub(crate) fn end_node(&mut self, end: End) -> Result<u32, EditError> {
        match end {
            End::Node(nr) => self
                .node(nr)
                .map(|n| n.nr)
                .ok_or(EditError::UnknownNode(nr)),
            End::Point([x, y]) => {
                let nr = first_free(1, self.nodes.iter().map(|n| n.nr));
                self.nodes.push(Node {
                    nr,
                    x,
                    y,
                    fix_x: false,
                    fix_y: false,
                    mass: 0.0,
                });
                Ok(nr)
            }
        }
    }

    pub(crate) fn add_angle(&mut self, value: f64, fixed: bool) -> u32 {
        let nr = first_free(FIRST_ANGLE, self.angles.iter().map(|a| a.nr));
        self.angles.push(Angle { nr, value, fixed });
        nr
    }

    fn element_nrs(&self) -> impl Iterator<Item = u32> + '_ {
        let couplings = self.couplings.iter().map(|c| c.nr);
        let connectors = self.connectors.iter().map(|c| c.nr);
        self.links
            .iter()
            .map(|l| l.nr)
            .chain(couplings)
            .chain(connectors)
            .chain(self.gears.iter().map(|g| g.nr))
            .chain(self.tracks.iter().map(|t| t.nr))
    }

    /// Index of an end of `link` that is supported in x and y.
    pub(crate) fn fixed_end(&self, link: &Link) -> Option<usize> {
        (0..2).find(|&i| self.node(link.nodes[i]).is_some_and(|n| n.fix_x && n.fix_y))
    }

    pub(crate) fn free_element_nr(&self) -> u32 {
        first_free(1, self.element_nrs())
    }

    /// Direction of the line between two nodes; 0 for an unknown node.
    pub(crate) fn line_angle(&self, nodes: [u32; 2]) -> f64 {
        match (self.node(nodes[0]), self.node(nodes[1])) {
            (Some(p), Some(q)) => (q.y - p.y).atan2(q.x - p.x),
            _ => 0.0,
        }
    }
}

/// Angles of `link` that no other link uses, each once.
fn own_angles(links: &[Link], link: &Link) -> Vec<u32> {
    let mut own: Vec<u32> = link
        .angles
        .into_iter()
        .filter(|a| {
            !links
                .iter()
                .any(|l| l.nr != link.nr && l.angles.contains(a))
        })
        .collect();
    own.dedup();
    own
}

/// Smallest number from `start` up that is not taken.
fn first_free(start: u32, taken: impl Iterator<Item = u32>) -> u32 {
    let taken: HashSet<u32> = taken.collect();
    let mut nr = start;
    while taken.contains(&nr) {
        nr += 1;
    }
    nr
}

/// Wraps an angle difference to `(-π, π]`.
fn wrap(x: f64) -> f64 {
    let r = x.rem_euclid(TAU);
    if r > PI { r - TAU } else { r }
}
