//! Springs, dampers, friction, sensors and external torques of a [`Sketch`].

use mc_kineto as kineto;
use mc_motion::CurveError;
use serde::{Deserialize, Serialize};

use crate::ops::End;
use crate::sketch::{EditError, Force, ForceBy, Sketch};

/// A new spring needs some stiffness: N/m between nodes, N·m/rad for angles.
const DEFAULT_STIFFNESS: [f64; 2] = [1000.0, 1.0];
/// New external loads: 10 N down, 1 N·m.
const DEFAULT_FORCE: [f64; 3] = [0.0, 10.0, -std::f64::consts::FRAC_PI_2];
const DEFAULT_TORQUE: [f64; 2] = [0.0, 1.0];

/// What a connector acts on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Between {
    /// The distance between two nodes.
    Nodes([u32; 2]),
    /// The rotation of the second angle against the first since the start.
    Angles([u32; 2]),
}

/// Force of a connector, see [`kineto::ConnectorLaw`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConnectorLaw {
    Sensor,
    Spring {
        stiffness: f64,
        free: f64,
    },
    /// Rows `[length, force]`.
    SpringCurve(Vec<[f64; 2]>),
    GasSpring {
        force: f64,
        length: f64,
        column: f64,
        exponent: f64,
    },
    Damper {
        damping: f64,
    },
    Friction {
        force: f64,
        speed: f64,
    },
}

/// A spring, damper, friction element or sensor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Connector {
    pub nr: u32,
    pub between: Between,
    pub law: ConnectorLaw,
}

/// Tabulated external torque on an angle; rows are `[argument, value]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Torque {
    pub angle: u32,
    pub by: ForceBy,
    pub rows: Vec<[f64; 2]>,
}

impl Between {
    pub fn numbers(self) -> [u32; 2] {
        match self {
            Self::Nodes(n) | Self::Angles(n) => n,
        }
    }
}

impl Connector {
    pub(crate) fn from_load(c: &kineto::Connector) -> Self {
        use kineto::ConnectorLaw as L;
        Self {
            nr: c.nr,
            between: match c.between {
                kineto::Between::Nodes(a, b) => Between::Nodes([a, b]),
                kineto::Between::Angles(a, b) => Between::Angles([a, b]),
            },
            law: match c.law {
                L::Sensor => ConnectorLaw::Sensor,
                L::Spring { stiffness, free } => ConnectorLaw::Spring { stiffness, free },
                L::SpringCurve(ref curve) => ConnectorLaw::SpringCurve(curve.rows().to_vec()),
                L::GasSpring {
                    force,
                    length,
                    column,
                    exponent,
                } => ConnectorLaw::GasSpring {
                    force,
                    length,
                    column,
                    exponent,
                },
                L::Damper { damping } => ConnectorLaw::Damper { damping },
                L::Friction { force, speed } => ConnectorLaw::Friction { force, speed },
            },
        }
    }

    pub(crate) fn to_load(&self) -> Result<kineto::Connector, EditError> {
        use kineto::ConnectorLaw as L;
        Ok(kineto::Connector {
            nr: self.nr,
            between: match self.between {
                Between::Nodes([a, b]) => kineto::Between::Nodes(a, b),
                Between::Angles([a, b]) => kineto::Between::Angles(a, b),
            },
            law: match self.law {
                ConnectorLaw::Sensor => L::Sensor,
                ConnectorLaw::Spring { stiffness, free } => L::Spring { stiffness, free },
                ConnectorLaw::SpringCurve(ref rows) => {
                    let curve = kineto::Curve::new(rows.clone());
                    L::SpringCurve(
                        curve.map_err(|why| EditError::BadSpringCurve { nr: self.nr, why })?,
                    )
                }
                ConnectorLaw::GasSpring {
                    force,
                    length,
                    column,
                    exponent,
                } => L::GasSpring {
                    force,
                    length,
                    column,
                    exponent,
                },
                ConnectorLaw::Damper { damping } => L::Damper { damping },
                ConnectorLaw::Friction { force, speed } => L::Friction { force, speed },
            },
        })
    }
}

impl Torque {
    pub(crate) fn from_load(t: &kineto::AngleTorque) -> Self {
        Self {
            angle: t.angle,
            by: ForceBy::from_load(t.arg),
            rows: t.curve.rows().to_vec(),
        }
    }

    pub(crate) fn to_load(&self) -> Result<kineto::AngleTorque, EditError> {
        Ok(kineto::AngleTorque {
            angle: self.angle,
            arg: self.by.to_load(),
            curve: kineto::Curve::new(self.rows.clone())
                .map_err(|why: CurveError| EditError::BadTorque(why))?,
        })
    }
}

impl Sketch {
    pub fn connector(&self, nr: u32) -> Option<&Connector> {
        self.connectors.iter().find(|c| c.nr == nr)
    }

    /// End points of a connector between nodes; `None` for angles.
    pub fn connector_ends(&self, nr: u32) -> Option<[[f64; 2]; 2]> {
        match self.connector(nr)?.between {
            Between::Nodes([a, b]) => Some([self.node(a)?.pos(), self.node(b)?.pos()]),
            Between::Angles(_) => None,
        }
    }

    /// Length of a connector in the drawn position; 0 for angles, which are
    /// measured from there.
    pub fn connector_length(&self, nr: u32) -> f64 {
        self.connector_ends(nr)
            .map_or(0.0, |[a, b]| (b[0] - a[0]).hypot(b[1] - a[1]))
    }

    /// Adds a relaxed spring between two nodes. An end in empty space is
    /// attached to the ground.
    pub fn add_connector(&mut self, from: End, to: End) -> Result<u32, EditError> {
        let mut ends = [0; 2];
        for (nr, end) in ends.iter_mut().zip([from, to]) {
            *nr = self.end_node(end)?;
            if let End::Point(_) = end {
                self.set_support(*nr, true, true)?;
            }
        }
        self.push_spring(Between::Nodes(ends))
    }

    /// Adds a relaxed rotary spring between link `nr` and a link that meets it
    /// at a node, or the ground at a fixed end.
    pub fn add_rotary_connector(&mut self, nr: u32, to: Option<u32>) -> Result<u32, EditError> {
        let link = *self.link(nr).ok_or(EditError::UnknownLink(nr))?;
        let angles = match to {
            Some(other) => {
                let other = *self.link(other).ok_or(EditError::UnknownLink(other))?;
                let [i, j] = link
                    .meets(&other)
                    .ok_or(EditError::NotAdjacent(nr, other.nr))?;
                [link.angles[i], other.angles[j]]
            }
            None => {
                let end = self.fixed_end(&link).ok_or(EditError::NoFixedEnd(nr))?;
                [self.add_angle(0.0, true), link.angles[end]]
            }
        };
        self.push_spring(Between::Angles(angles))
    }

    fn push_spring(&mut self, between: Between) -> Result<u32, EditError> {
        let nr = self.free_element_nr();
        self.connectors.push(Connector {
            nr,
            between,
            law: ConnectorLaw::Sensor,
        });
        let law = self.default_law(nr, 1);
        self.edit_connector(nr, |c| c.law = law)?;
        Ok(nr)
    }

    /// Law number `index`, in the order of [`ConnectorLaw`], with values that
    /// suit connector `nr`.
    pub fn default_law(&self, nr: u32, index: usize) -> ConnectorLaw {
        let length = self.connector_length(nr);
        let rotary = self
            .connector(nr)
            .is_some_and(|c| matches!(c.between, Between::Angles(_)));
        let stiffness = DEFAULT_STIFFNESS[usize::from(rotary)];
        // Large enough to show a slope: the length, or one radian.
        let span = if length > 0.0 { length } else { 1.0 };
        match index {
            1 => ConnectorLaw::Spring {
                stiffness,
                free: length,
            },
            2 => ConnectorLaw::SpringCurve(vec![[length, 0.0], [length + span, stiffness * span]]),
            3 => ConnectorLaw::GasSpring {
                force: 100.0,
                length,
                column: span,
                exponent: 1.0,
            },
            4 => ConnectorLaw::Damper {
                damping: 0.01 * stiffness,
            },
            5 => ConnectorLaw::Friction {
                force: 0.01 * stiffness,
                speed: 1e-3,
            },
            _ => ConnectorLaw::Sensor,
        }
    }

    /// Changes connector `nr` in place.
    pub fn edit_connector(
        &mut self,
        nr: u32,
        f: impl FnOnce(&mut Connector),
    ) -> Result<(), EditError> {
        self.connectors
            .iter_mut()
            .find(|c| c.nr == nr)
            .map(f)
            .ok_or(EditError::UnknownConnector(nr))
    }

    /// Deletes a connector and its nodes that nothing else uses. Nodes
    /// supported in x and y stay.
    pub fn delete_connector(&mut self, nr: u32) -> Result<(), EditError> {
        let old = self
            .connector(nr)
            .ok_or(EditError::UnknownConnector(nr))?
            .between;
        self.connectors.retain(|c| c.nr != nr);
        if let Between::Nodes(nodes) = old {
            let alone: Vec<u32> = nodes
                .into_iter()
                .filter(|&n| self.connectors_of_node(n).is_empty())
                .collect();
            self.remove_loose(&alone);
        }
        self.prune();
        Ok(())
    }

    /// Connectors acting on node `nr`.
    pub fn connectors_of_node(&self, nr: u32) -> Vec<u32> {
        let touches = |b: Between| matches!(b, Between::Nodes(n) if n.contains(&nr));
        self.connector_nrs(touches)
    }

    /// Rotary connectors acting on link `nr`.
    pub fn connectors_of_link(&self, nr: u32) -> Vec<u32> {
        let Some(link) = self.link(nr) else {
            return Vec::new();
        };
        let touches = |b: Between| matches!(b, Between::Angles(a) if a.iter().any(|a| link.angles.contains(a)));
        self.connector_nrs(touches)
    }

    fn connector_nrs(&self, touches: impl Fn(Between) -> bool) -> Vec<u32> {
        let found = self.connectors.iter().filter(|c| touches(c.between));
        found.map(|c| c.nr).collect()
    }

    /// Adds a constant force on node `nr`.
    pub fn add_force(&mut self, nr: u32) -> Result<(), EditError> {
        self.node(nr).ok_or(EditError::UnknownNode(nr))?;
        self.forces.push(Force {
            node: nr,
            by: ForceBy::Time,
            rows: vec![DEFAULT_FORCE],
        });
        Ok(())
    }

    /// Adds a constant torque on link `nr`.
    pub fn add_torque(&mut self, nr: u32) -> Result<(), EditError> {
        let link = self.link(nr).ok_or(EditError::UnknownLink(nr))?;
        self.torques.push(Torque {
            angle: link.angles[0],
            by: ForceBy::Time,
            rows: vec![DEFAULT_TORQUE],
        });
        Ok(())
    }
}
