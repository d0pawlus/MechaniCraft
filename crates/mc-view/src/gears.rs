//! Wheels of gears, belts and racks placed in the frames of the animation.

use mc_core::{Element, ElementKind, Mechanism};

use crate::document::Document;

/// Distance of two rims, relative to the radii, up to which they touch.
const CONTACT_TOL: f64 = 1e-6;

/// A wheel in one state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelPose {
    pub center: [f64; 2],
    pub radius: f64,
    /// Rotation since the start in radians.
    pub turned: f64,
}

/// How a belt runs around its two wheels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeltKind {
    Open,
    Crossed,
}

/// The wheels of one element in one state.
#[derive(Debug, Clone, PartialEq)]
pub struct GearPose {
    pub element_nr: u32,
    /// Two wheels, or the only one of a rack.
    pub wheels: Vec<WheelPose>,
    /// Set for wheels that did not touch at the start.
    pub belt: Option<BeltKind>,
}

impl GearPose {
    /// Places element `e` at coordinates `q`; `None` for elements without
    /// wheels.
    fn new(mech: &Mechanism, e: &Element, q: &[f64]) -> Option<Self> {
        let start = |id: mc_core::CoordId| mech.coords[id.0].value0;
        let wheel = |c: &[mc_core::CoordId; 2], a: &mc_core::CoordId, radius| WheelPose {
            center: [q[c[0].0], q[c[1].0]],
            radius,
            turned: q[a.0] - start(*a),
        };
        let (wheels, belt) = match &e.kind {
            ElementKind::Gear {
                p,
                q: qn,
                a,
                b,
                radii: [r1, r2],
                same_way,
                ..
            } => {
                let distance = (start(qn[0]) - start(p[0])).hypot(start(qn[1]) - start(p[1]));
                let contact = if *same_way { (r1 - r2).abs() } else { r1 + r2 };
                let belt = if *same_way {
                    BeltKind::Open
                } else {
                    BeltKind::Crossed
                };
                let apart = (distance - contact).abs() > CONTACT_TOL * (r1 + r2);
                (
                    vec![wheel(p, a, *r1), wheel(qn, b, *r2)],
                    apart.then_some(belt),
                )
            }
            ElementKind::Rack {
                p,
                q: qn,
                a,
                direction,
                ..
            } => {
                let d = [start(p[0]) - start(qn[0]), start(p[1]) - start(qn[1])];
                let height = direction.cos() * d[1] - direction.sin() * d[0];
                (vec![wheel(p, a, height.abs())], None)
            }
            _ => return None,
        };
        Some(Self {
            element_nr: e.nr,
            wheels,
            belt,
        })
    }

    /// Opposite corners of the rectangles around the wheels.
    pub(crate) fn corners(&self) -> impl Iterator<Item = [f64; 2]> {
        self.wheels.iter().flat_map(|w| {
            let ([x, y], r) = (w.center, w.radius);
            [[x - r, y - r], [x + r, y + r]]
        })
    }
}

/// Wheels of `mech` at coordinates `q`, in element order.
pub(crate) fn poses<'a>(mech: &'a Mechanism, q: &'a [f64]) -> impl Iterator<Item = GearPose> + 'a {
    let elements = mech.elements.iter();
    elements.filter_map(|e| GearPose::new(mech, e, q))
}

impl Document {
    /// Wheels placed in `frame`; empty for an unknown frame.
    pub fn gears(&self, frame: usize) -> Vec<GearPose> {
        let state = self.trajectory.states.get(frame);
        state.map_or(Vec::new(), |s| {
            poses(&self.project.mechanism, &s.q).collect()
        })
    }
}
