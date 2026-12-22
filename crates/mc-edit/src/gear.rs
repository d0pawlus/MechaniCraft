//! Gears, belts and racks of a [`Sketch`].

use mc_core::{CoordId, Element, ElementKind, Mechanism, MechanismBuilder};
use mc_kineto::AngleInertia;
use serde::{Deserialize, Serialize};

use crate::ops::{Drive, DriveKind};
use crate::sketch::{EditError, Sketch, number};

const DEFAULT_TEETH: [f64; 2] = [20.0, 20.0];
/// Radius of a new belt wheel as a fraction of the distance of the centres.
const DEFAULT_WHEEL: f64 = 0.2;

/// A wheel centred at a node; it turns with an angle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wheel {
    pub node: u32,
    pub angle: u32,
}

/// What a wheel works against.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mesh {
    /// Another gear. The radii follow from the teeth and the distance.
    Gear {
        wheel: Wheel,
        teeth: [f64; 2],
        internal: bool,
    },
    /// A wheel joined by a belt or chain.
    Belt {
        wheel: Wheel,
        radii: [f64; 2],
        crossed: bool,
    },
    /// A straight link.
    Rack { link: u32 },
}

/// A numbered pair of a wheel and its counterpart.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gear {
    pub nr: u32,
    pub wheel: Wheel,
    pub mesh: Mesh,
    /// Moments of inertia of its wheels about their centres.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub inertia: [f64; 2],
}

fn is_zero(inertia: &[f64; 2]) -> bool {
    *inertia == [0.0; 2]
}

/// What a wheel turns with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Shaft {
    /// Held still.
    Ground,
    /// Turns on its own.
    Free,
    Link(u32),
    /// The wheel of another gear on the same shaft.
    Gear(u32),
}

impl Gear {
    /// Its wheels: two, or one for a rack.
    pub fn wheels(&self) -> Vec<Wheel> {
        match self.mesh {
            Mesh::Gear { wheel, .. } | Mesh::Belt { wheel, .. } => vec![self.wheel, wheel],
            Mesh::Rack { .. } => vec![self.wheel],
        }
    }

    fn wheel_mut(&mut self, index: usize) -> Option<&mut Wheel> {
        match (index, &mut self.mesh) {
            (0, _) => Some(&mut self.wheel),
            (1, Mesh::Gear { wheel, .. } | Mesh::Belt { wheel, .. }) => Some(wheel),
            _ => None,
        }
    }
}

impl Sketch {
    pub fn gear(&self, nr: u32) -> Option<&Gear> {
        self.gears.iter().find(|g| g.nr == nr)
    }

    /// Centre and radius of every wheel of gear `nr`; empty when they cannot
    /// be determined.
    pub fn gear_circles(&self, nr: u32) -> Vec<([f64; 2], f64)> {
        let circles = self.gear(nr).and_then(|gear| {
            let centres: Option<Vec<_>> = gear
                .wheels()
                .iter()
                .map(|w| self.node(w.node).map(|n| n.pos()))
                .collect();
            Some(centres?.into_iter().zip(self.radii(gear)?).collect())
        });
        circles.unwrap_or_default()
    }

    /// Radii of the wheels in the drawn position.
    fn radii(&self, gear: &Gear) -> Option<Vec<f64>> {
        let centre = self.node(gear.wheel.node)?.pos();
        match gear.mesh {
            Mesh::Belt { radii, .. } => Some(radii.to_vec()),
            Mesh::Gear {
                wheel,
                teeth: [z1, z2],
                internal,
            } => {
                let other = self.node(wheel.node)?.pos();
                let distance = (other[0] - centre[0]).hypot(other[1] - centre[1]);
                let sum = if internal { (z1 - z2).abs() } else { z1 + z2 };
                let module = distance / sum;
                (z1 > 0.0 && z2 > 0.0 && module.is_finite()).then(|| vec![z1 * module, z2 * module])
            }
            Mesh::Rack { link } => {
                let [p, q] = self.link_ends(link)?;
                let d = [q[0] - p[0], q[1] - p[1]];
                let cross = d[0] * (centre[1] - p[1]) - d[1] * (centre[0] - p[0]);
                Some(vec![cross.abs() / d[0].hypot(d[1])])
            }
        }
    }

    pub(crate) fn build_gears(&self, b: &mut MechanismBuilder) -> Result<(), EditError> {
        for g in &self.gears {
            let w = g.wheel;
            match g.mesh {
                Mesh::Gear { wheel, .. } | Mesh::Belt { wheel, .. } => {
                    for w in g.wheels() {
                        self.node(w.node).ok_or(EditError::UnknownNode(w.node))?;
                    }
                    let radii = self.radii(g).ok_or(EditError::BadTeeth(g.nr))?;
                    let same_way = match g.mesh {
                        Mesh::Gear { internal, .. } => internal,
                        Mesh::Belt { crossed, .. } => !crossed,
                        Mesh::Rack { .. } => false,
                    };
                    b.gear(
                        g.nr,
                        [w.node, wheel.node],
                        [w.angle, wheel.angle],
                        [radii[0], radii[1]],
                        same_way,
                    );
                }
                Mesh::Rack { link: nr } => {
                    let link = self.link(nr).ok_or(EditError::UnknownLink(nr))?;
                    b.rack(
                        g.nr,
                        [w.node, link.nodes[0]],
                        [w.angle, link.angles[0]],
                        self.line_angle(link.nodes),
                    );
                }
            }
        }
        Ok(())
    }

    /// Gear with the same motion as element `e` of a mechanism. A pair of
    /// wheels becomes a belt, which takes any radii.
    pub(crate) fn gear_from_element(mech: &Mechanism, e: &Element) -> Option<Gear> {
        let wheel = |centre: &[CoordId; 2], angle: CoordId| Wheel {
            node: number(mech, centre[0]),
            angle: number(mech, angle),
        };
        let (wheel, mesh) = match &e.kind {
            ElementKind::Gear {
                p,
                q,
                a,
                b,
                radii,
                same_way,
                ..
            } => {
                let mesh = Mesh::Belt {
                    wheel: wheel(q, *b),
                    radii: *radii,
                    crossed: !same_way,
                };
                (wheel(p, *a), mesh)
            }
            ElementKind::Rack { p, q, a, b, .. } => {
                let link = mech.elements.iter().find(|l| match &l.kind {
                    ElementKind::Beam { p, a, .. } | ElementKind::Slider { p, a, .. } => {
                        p == q && a == b
                    }
                    _ => false,
                })?;
                (wheel(p, *a), Mesh::Rack { link: link.nr })
            }
            _ => return None,
        };
        Some(Gear {
            nr: e.nr,
            wheel,
            mesh,
            inertia: [0.0; 2],
        })
    }

    /// Adds a pair of equal gears centred at two nodes. Each turns with a link
    /// at its node, unless that link joins the two centres.
    pub fn add_gear(&mut self, a: u32, b: u32) -> Result<u32, EditError> {
        let nr = self.free_element_nr();
        let mut wheels = [Wheel { node: a, angle: 0 }, Wheel { node: b, angle: 0 }];
        for (wheel, other) in wheels.iter_mut().zip([b, a]) {
            self.node(wheel.node)
                .ok_or(EditError::UnknownNode(wheel.node))?;
            let shaft = self.default_shaft(wheel.node, Some(other));
            wheel.angle = self.shaft_angle(wheel.node, shaft)?;
        }
        self.gears.push(Gear {
            nr,
            wheel: wheels[0],
            mesh: Mesh::Gear {
                wheel: wheels[1],
                teeth: DEFAULT_TEETH,
                internal: false,
            },
            inertia: [0.0; 2],
        });
        Ok(nr)
    }

    /// Adds a wheel centred at `node` that rolls along `link`.
    pub fn add_rack(&mut self, node: u32, link: u32) -> Result<u32, EditError> {
        self.node(node).ok_or(EditError::UnknownNode(node))?;
        self.link(link).ok_or(EditError::UnknownLink(link))?;
        let nr = self.free_element_nr();
        let shaft = self.default_shaft(node, None);
        let angle = self.shaft_angle(node, shaft)?;
        self.gears.push(Gear {
            nr,
            wheel: Wheel { node, angle },
            mesh: Mesh::Rack { link },
            inertia: [0.0; 2],
        });
        Ok(nr)
    }

    fn default_shaft(&self, node: u32, other: Option<u32>) -> Shaft {
        let joins = |l: &&crate::Link| other.is_none_or(|o| !l.nodes.contains(&o));
        let mut links = self.links.iter().filter(|l| l.nodes.contains(&node));
        if let Some(link) = links.find(joins) {
            return Shaft::Link(link.nr);
        }
        let on_node = |g: &&Gear| g.wheels().iter().any(|w| w.node == node);
        self.gears
            .iter()
            .find(on_node)
            .map_or(Shaft::Free, |g| Shaft::Gear(g.nr))
    }

    /// What wheel `index` of gear `nr` can turn with.
    pub fn shafts(&self, nr: u32, index: usize) -> Vec<Shaft> {
        let Some(wheel) = self.gear(nr).and_then(|g| g.wheels().get(index).copied()) else {
            return Vec::new();
        };
        let links = self.links.iter().filter(|l| l.nodes.contains(&wheel.node));
        let links = links.map(|l| Shaft::Link(l.nr));
        let on_node = |g: &&Gear| g.nr != nr && g.wheels().iter().any(|w| w.node == wheel.node);
        let gears = self.gears.iter().filter(on_node);
        let gears = gears.map(|g| Shaft::Gear(g.nr));
        [Shaft::Free, Shaft::Ground]
            .into_iter()
            .chain(links)
            .chain(gears)
            .collect()
    }

    /// What wheel `index` of gear `nr` turns with now.
    pub fn shaft(&self, nr: u32, index: usize) -> Option<Shaft> {
        let wheel = *self.gear(nr)?.wheels().get(index)?;
        if let Some(l) = self.links.iter().find(|l| l.angles.contains(&wheel.angle)) {
            return Some(Shaft::Link(l.nr));
        }
        let shares = |g: &&Gear| g.nr != nr && g.wheels().contains(&wheel);
        if let Some(g) = self.gears.iter().find(shares) {
            return Some(Shaft::Gear(g.nr));
        }
        let held = self.angles.iter().any(|a| a.nr == wheel.angle && a.fixed);
        Some(if held { Shaft::Ground } else { Shaft::Free })
    }

    /// Makes wheel `index` of gear `nr` turn with `shaft`.
    pub fn set_shaft(&mut self, nr: u32, index: usize, shaft: Shaft) -> Result<(), EditError> {
        let unknown = EditError::UnknownGear(nr);
        let Wheel { node, angle: old } = self.wheel(nr, index)?;
        let angle = self.shaft_angle(node, shaft)?;
        let gear = self.gears.iter_mut().find(|g| g.nr == nr);
        gear.and_then(|g| g.wheel_mut(index)).ok_or(unknown)?.angle = angle;
        self.release_angle(old);
        self.prune();
        Ok(())
    }

    fn wheel(&self, nr: u32, index: usize) -> Result<Wheel, EditError> {
        self.gear(nr)
            .and_then(|g| g.wheels().get(index).copied())
            .ok_or(EditError::UnknownGear(nr))
    }

    /// Drops the motor of an angle that no link or wheel turns with any more.
    fn release_angle(&mut self, angle: u32) {
        let on_link = self.links.iter().any(|l| l.angles.contains(&angle));
        let mut wheels = self.gears.iter().flat_map(|g| g.wheels());
        if !on_link && !wheels.any(|w| w.angle == angle) {
            self.couplings.retain(|c| !c.angles.contains(&angle));
        }
    }

    /// The drive that turns wheel `index` of gear `nr`.
    pub fn drive_of_wheel(&self, nr: u32, index: usize) -> Option<Drive> {
        let angle = self.wheel(nr, index).ok()?.angle;
        let motors = self.couplings.iter().filter(|c| c.angles.contains(&angle));
        let mut driven = motors.filter(|c| self.inputs.iter().any(|i| i.element == c.nr));
        driven.next().map(|c| Drive {
            element: c.nr,
            kind: DriveKind::Rotation,
        })
    }

    /// Drives wheel `index` of gear `nr` against the ground.
    pub fn add_wheel_drive(&mut self, nr: u32, index: usize) -> Result<Drive, EditError> {
        let Wheel { node, angle } = self.wheel(nr, index)?;
        if self.drive_of_wheel(nr, index).is_some() {
            return Err(EditError::WheelDriven(node));
        }
        if !self.node(node).is_some_and(|n| n.fix_x && n.fix_y) {
            return Err(EditError::WheelNeedsGround(node));
        }
        Ok(self.drive_angle(angle))
    }

    pub(crate) fn wheel_inertias(&self) -> Vec<AngleInertia> {
        let wheels = self.gears.iter().flat_map(|g| {
            let wheels = g.wheels().into_iter().zip(g.inertia);
            wheels.map(|(w, inertia)| AngleInertia {
                angle: w.angle,
                inertia,
            })
        });
        wheels.filter(|i| i.inertia != 0.0).collect()
    }

    /// Gives an inertia to a wheel that turns with `angle`: the first one
    /// without inertia, if there is any.
    pub(crate) fn add_wheel_inertia(&mut self, angle: u32, inertia: f64) {
        let wheels = |g: &Gear| g.wheels().into_iter().enumerate();
        let slots = self.gears.iter().enumerate();
        let slots: Vec<(usize, usize)> = slots
            .flat_map(|(i, g)| wheels(g).map(move |(k, w)| (i, k, w.angle)))
            .filter(|&(.., a)| a == angle)
            .map(|(i, k, _)| (i, k))
            .collect();
        let empty = |&&(i, k): &&(usize, usize)| self.gears[i].inertia[k] == 0.0;
        if let Some(&(i, k)) = slots.iter().find(empty).or(slots.first()) {
            self.gears[i].inertia[k] += inertia;
        }
    }

    fn shaft_angle(&mut self, node: u32, shaft: Shaft) -> Result<u32, EditError> {
        match shaft {
            Shaft::Free => Ok(self.add_angle(0.0, false)),
            Shaft::Ground => Ok(self.add_angle(0.0, true)),
            Shaft::Link(nr) => {
                let link = self.link(nr).ok_or(EditError::UnknownLink(nr))?;
                let end = usize::from(link.nodes[0] != node);
                Ok(link.angles[end])
            }
            Shaft::Gear(nr) => self
                .gear(nr)
                .and_then(|g| g.wheels().into_iter().find(|w| w.node == node))
                .map(|w| w.angle)
                .ok_or(EditError::UnknownGear(nr)),
        }
    }

    /// Changes how the two wheels of gear `nr` work together: as gears, or
    /// with a belt whose wheels fit between the centres.
    pub fn set_belt(&mut self, nr: u32, belt: bool) -> Result<(), EditError> {
        let gear = *self.gear(nr).ok_or(EditError::UnknownGear(nr))?;
        let mesh = match gear.mesh {
            Mesh::Gear { wheel, teeth, .. } if belt => {
                let [a, b] = [gear.wheel.node, wheel.node]
                    .map(|n| self.node(n).map_or([0.0; 2], |n| n.pos()));
                let distance = (b[0] - a[0]).hypot(b[1] - a[1]);
                let largest = teeth[0].max(teeth[1]);
                Mesh::Belt {
                    wheel,
                    radii: teeth.map(|z| DEFAULT_WHEEL * distance * z / largest),
                    crossed: false,
                }
            }
            Mesh::Belt { wheel, .. } if !belt => Mesh::Gear {
                wheel,
                teeth: DEFAULT_TEETH,
                internal: false,
            },
            same => same,
        };
        self.edit_gear(nr, |g| g.mesh = mesh)
    }

    /// Changes gear `nr` in place.
    pub fn edit_gear(&mut self, nr: u32, f: impl FnOnce(&mut Gear)) -> Result<(), EditError> {
        self.gears
            .iter_mut()
            .find(|g| g.nr == nr)
            .map(f)
            .ok_or(EditError::UnknownGear(nr))
    }

    pub fn delete_gear(&mut self, nr: u32) -> Result<(), EditError> {
        let gear = *self.gear(nr).ok_or(EditError::UnknownGear(nr))?;
        self.gears.retain(|g| g.nr != nr);
        for wheel in gear.wheels() {
            self.release_angle(wheel.angle);
        }
        self.prune();
        Ok(())
    }

    /// Racks made of link `nr`.
    pub fn racks_on_link(&self, nr: u32) -> Vec<u32> {
        let on_link = |g: &&Gear| matches!(g.mesh, Mesh::Rack { link } if link == nr);
        self.gears.iter().filter(on_link).map(|g| g.nr).collect()
    }

    /// Gears with a wheel centred at node `nr`.
    pub fn gears_of_node(&self, nr: u32) -> Vec<u32> {
        let here = |g: &&Gear| g.wheels().iter().any(|w| w.node == nr);
        self.gears.iter().filter(here).map(|g| g.nr).collect()
    }
}
