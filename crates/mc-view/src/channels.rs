//! Time series that can be plotted: coordinates and their derivatives,
//! driving forces and power, lengths and forces of connectors.

use mc_core::{CoordId, CoordLabel, Mechanism, Trajectory};
use mc_kineto::{ConnectorLaw, ForceState, ForceTrajectory, Loads};
use mc_samfile::Project;

use crate::document::Document;
use crate::formula::{Formula, FormulaError};

/// Which time derivative of a coordinate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Derivative {
    Value,
    Rate,
    Accel,
}

impl Derivative {
    pub const ALL: [Self; 3] = [Self::Value, Self::Rate, Self::Accel];

    fn suffix(self) -> &'static str {
        match self {
            Self::Value => "",
            Self::Rate => "'",
            Self::Accel => "''",
        }
    }
}

/// One plottable series.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Channel {
    /// A free coordinate (node x/y or angle) or one of its derivatives.
    Coord { id: CoordId, derivative: Derivative },
    /// Driving force or torque of input `i`.
    Driving(usize),
    /// Driving power of input `i`.
    Power(usize),
    /// Length or rotation of connector `i`, or one of its derivatives.
    Connector {
        index: usize,
        derivative: Derivative,
    },
    /// Force or torque of connector `i`, positive when it pulls.
    ConnectorForce(usize),
    /// Force or torque that the support exerts on a fixed coordinate.
    Reaction(CoordId),
}

impl Channel {
    /// Whether it needs the kinetostatic results.
    pub fn is_force(self) -> bool {
        match self {
            Self::Coord { .. } | Self::Connector { .. } => false,
            Self::Driving(_) | Self::Power(_) | Self::ConnectorForce(_) | Self::Reaction(_) => true,
        }
    }
}

impl Channel {
    /// Which derivative it is, for channels that have them.
    pub fn derivative(self) -> Option<Derivative> {
        match self {
            Self::Coord { derivative, .. } | Self::Connector { derivative, .. } => Some(derivative),
            _ => None,
        }
    }

    /// The same quantity with another derivative.
    pub fn with_derivative(self, derivative: Derivative) -> Self {
        match self {
            Self::Coord { id, .. } => Self::Coord { id, derivative },
            Self::Connector { index, .. } => Self::Connector { index, derivative },
            other => other,
        }
    }
}

/// Results of an analysis from which channels are read.
#[derive(Debug, Clone, Copy)]
pub struct Results<'a> {
    pub mechanism: &'a Mechanism,
    pub loads: &'a Loads,
    pub trajectory: &'a Trajectory,
    pub forces: Option<&'a ForceTrajectory>,
}

/// What a name in a formula stands for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quantity {
    Time,
    Channel(Channel),
}

impl Document {
    pub fn results(&self) -> Results<'_> {
        Results::new(&self.project, &self.trajectory, self.forces.as_ref())
    }

    /// See [`Results::channels`].
    pub fn channels(&self) -> Vec<Channel> {
        self.results().channels()
    }

    /// See [`Results::label`].
    pub fn label(&self, channel: Channel) -> String {
        self.results().label(channel)
    }

    /// See [`Results::channel_by_label`].
    pub fn channel_by_label(&self, label: &str) -> Option<Channel> {
        self.results().channel_by_label(label)
    }

    /// See [`Results::samples`].
    pub fn samples(&self, channel: Channel) -> Vec<[f64; 2]> {
        self.results().samples(channel)
    }

    /// Channel shown when a document opens: x of the highest-numbered node
    /// that moves in x (typically the output slider), else the first channel.
    pub fn default_channel(&self) -> Option<Channel> {
        self.scene
            .nodes
            .iter()
            .rev()
            .find(|n| !n.fixed_x)
            .and_then(|n| self.node_channel(n.nr, 'x', Derivative::Value))
            .or_else(|| self.channels().first().copied())
    }

    /// Node whose path is traced when a document opens: the first node free
    /// in both x and y.
    pub fn default_path_node(&self) -> Option<u32> {
        self.scene
            .nodes
            .iter()
            .find(|n| !n.fixed_x && !n.fixed_y)
            .map(|n| n.nr)
    }

    /// Channel of node `nr`, axis `'x'` or `'y'`.
    pub fn node_channel(&self, nr: u32, axis: char, derivative: Derivative) -> Option<Channel> {
        let (x, y) = self.project.mechanism.node(nr)?;
        let id = match axis {
            'x' => x,
            'y' => y,
            _ => return None,
        };
        Some(Channel::Coord { id, derivative })
    }
}

impl<'a> Results<'a> {
    pub fn new(
        project: &'a Project,
        trajectory: &'a Trajectory,
        forces: Option<&'a ForceTrajectory>,
    ) -> Self {
        Self {
            mechanism: &project.mechanism,
            loads: &project.loads,
            trajectory,
            forces,
        }
    }

    /// Channels in display order: free coordinates (each with value, rate and
    /// acceleration), then length and force of every connector, then, when
    /// forces are available, driving force and power of every input and the
    /// reactions. Fixed coordinates are constant and left out.
    pub fn channels(&self) -> Vec<Channel> {
        let has_forces = self.forces.is_some();
        let connectors = self.loads.connectors.iter().enumerate();
        let connectors = connectors.flat_map(|(index, c)| {
            let acts = has_forces && c.law != ConnectorLaw::Sensor;
            Derivative::ALL
                .map(|derivative| Channel::Connector { index, derivative })
                .into_iter()
                .chain(acts.then_some(Channel::ConnectorForce(index)))
        });
        let n_inputs = if has_forces {
            self.mechanism.inputs.len()
        } else {
            0
        };
        let forces = (0..n_inputs).flat_map(|i| [Channel::Driving(i), Channel::Power(i)]);
        let reactions = self.coords(true).filter(|_| has_forces);
        self.coord_channels(false)
            .chain(connectors)
            .chain(forces)
            .chain(reactions.map(Channel::Reaction))
            .collect()
    }

    /// Heading under which `channel` is listed.
    pub fn group(&self, channel: Channel) -> &'static str {
        match channel {
            Channel::Coord { id, .. } => {
                let coord = self.mechanism.coords.get(id.0);
                match coord.map(|c| c.label) {
                    Some(CoordLabel::Angle(_)) => "Angles",
                    _ => "Nodes",
                }
            }
            Channel::Connector { .. } | Channel::ConnectorForce(_) => "Connectors",
            Channel::Driving(_) | Channel::Power(_) => "Drives",
            Channel::Reaction(_) => "Reactions",
        }
    }

    /// Coordinates that are fixed or free, without those of the solver.
    fn coords(&self, fixed: bool) -> impl Iterator<Item = CoordId> + 'a {
        let coords = self.mechanism.coords.iter().enumerate();
        coords
            .filter(move |(_, c)| c.fixed == fixed && !matches!(c.label, CoordLabel::Internal(_)))
            .map(|(i, _)| CoordId(i))
    }

    fn coord_channels(&self, fixed: bool) -> impl Iterator<Item = Channel> + 'a {
        self.coords(fixed)
            .flat_map(|id| Derivative::ALL.map(|derivative| Channel::Coord { id, derivative }))
    }

    /// Short label: `x3`, `y2'` (velocity), `A1001''` (acceleration),
    /// `DRV3` and `PWR3` (driving force and power of the input on element 3,
    /// as in the CLI output), `E7` and `F7` (length or rotation, and force of
    /// connector 7), `RX1`, `RY1` and `RA5` (reactions on node 1 and angle 5).
    pub fn label(&self, channel: Channel) -> String {
        let name = |id: CoordId, [x, y, a]: [&str; 3]| {
            let coord = self.mechanism.coords.get(id.0);
            match coord.map(|c| c.label) {
                Some(CoordLabel::NodeX(nr)) => format!("{x}{nr}"),
                Some(CoordLabel::NodeY(nr)) => format!("{y}{nr}"),
                Some(CoordLabel::Angle(nr)) => format!("{a}{nr}"),
                Some(CoordLabel::Internal(nr)) => format!("I{nr}"),
                None => format!("?{}", id.0),
            }
        };
        match channel {
            Channel::Coord { id, derivative } => {
                format!("{}{}", name(id, ["x", "y", "A"]), derivative.suffix())
            }
            Channel::Reaction(id) => name(id, ["RX", "RY", "RA"]),
            Channel::Driving(i) => format!("DRV{}", input_nr(self, i)),
            Channel::Power(i) => format!("PWR{}", input_nr(self, i)),
            Channel::Connector { index, derivative } => {
                format!("E{}{}", connector_nr(self, index), derivative.suffix())
            }
            Channel::ConnectorForce(i) => format!("F{}", connector_nr(self, i)),
        }
    }

    /// The channel with `label`, if there is one. Coordinate ids change when a
    /// mechanism is edited, labels do not.
    pub fn channel_by_label(&self, label: &str) -> Option<Channel> {
        self.channels()
            .into_iter()
            .find(|&c| self.label(c) == label)
    }

    /// Values of `formula` at every time for which all its channels have one.
    pub fn formula_samples(&self, formula: &Formula) -> Result<Vec<[f64; 2]>, FormulaError> {
        let names = formula.names().iter();
        let quantities: Vec<Quantity> =
            names.map(|n| self.quantity(n)).collect::<Result<_, _>>()?;
        Ok(self.evaluate(formula, &quantities))
    }

    /// What `name` stands for in a formula: the time `t` or a channel. Fixed
    /// coordinates count too.
    pub fn quantity(&self, name: &str) -> Result<Quantity, FormulaError> {
        if name == "t" {
            return Ok(Quantity::Time);
        }
        let mut channels = self.channels().into_iter().chain(self.coord_channels(true));
        channels
            .find(|&c| self.label(c) == name)
            .map(Quantity::Channel)
            .ok_or_else(|| FormulaError::UnknownName(name.to_owned()))
    }

    /// Like [`Results::formula_samples`] with names already looked up, for
    /// repeated use with mechanisms of the same structure.
    pub fn evaluate(&self, formula: &Formula, quantities: &[Quantity]) -> Vec<[f64; 2]> {
        let columns: Vec<Option<Vec<[f64; 2]>>> = quantities
            .iter()
            .map(|q| match q {
                Quantity::Time => None,
                Quantity::Channel(c) => Some(self.samples(*c)),
            })
            .collect();
        let mut values = vec![0.0; columns.len()];
        let states = self.trajectory.states.iter().enumerate();
        states
            .map_while(|(i, state)| {
                for (value, column) in values.iter_mut().zip(&columns) {
                    *value = match column {
                        None => state.t,
                        Some(samples) => samples.get(i)?[1],
                    };
                }
                Some([state.t, formula.eval(&values)])
            })
            .collect()
    }

    /// `(t, value)` samples of `channel`; empty when the data is missing.
    pub fn samples(&self, channel: Channel) -> Vec<[f64; 2]> {
        match channel {
            Channel::Coord { id, derivative } => self
                .trajectory
                .states
                .iter()
                .map_while(|s| {
                    let v = match derivative {
                        Derivative::Value => &s.q,
                        Derivative::Rate => &s.qd,
                        Derivative::Accel => &s.qdd,
                    };
                    Some([s.t, *v.get(id.0)?])
                })
                .collect(),
            Channel::Driving(i) => self.force_samples(|f| f.driving.get(i).copied()),
            Channel::Power(i) => self.force_samples(|f| f.power.get(i).copied()),
            Channel::Reaction(id) => self.force_samples(|f| f.reactions.get(id.0).copied()),
            Channel::ConnectorForce(i) => self.force_samples(|f| f.connectors.get(i).copied()),
            Channel::Connector { index, derivative } => {
                let Some(connector) = self.loads.connectors.get(index) else {
                    return Vec::new();
                };
                self.trajectory
                    .states
                    .iter()
                    .map_while(|s| {
                        let mech = self.mechanism;
                        let m = connector.between.measure(mech, &s.q, &s.qd, &s.qdd)?;
                        let v = match derivative {
                            Derivative::Value => m.value,
                            Derivative::Rate => m.rate,
                            Derivative::Accel => m.accel,
                        };
                        Some([s.t, v])
                    })
                    .collect()
            }
        }
    }

    fn force_samples(&self, pick: impl Fn(&ForceState) -> Option<f64>) -> Vec<[f64; 2]> {
        let Some(forces) = self.forces else {
            return Vec::new();
        };
        forces
            .states
            .iter()
            .map_while(|f| Some([f.t, pick(f)?]))
            .collect()
    }
}

fn connector_nr(results: &Results, i: usize) -> String {
    let connector = results.loads.connectors.get(i);
    connector.map_or_else(|| format!("?{i}"), |c| c.nr.to_string())
}

fn input_nr(results: &Results, i: usize) -> String {
    let input = results.mechanism.inputs.get(i);
    input.map_or_else(|| format!("?{i}"), |inp| inp.element_nr.to_string())
}
