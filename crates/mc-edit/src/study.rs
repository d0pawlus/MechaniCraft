//! What an optimization may change and what it aims for.

use serde::{Deserialize, Serialize};

use crate::sketch::{EditError, Sketch};

/// Most design variables of a study.
pub const MAX_VARIABLES: usize = 50;

/// A dimension of a sketch that can be varied.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Parameter {
    NodeX(u32),
    NodeY(u32),
}

impl Parameter {
    pub fn node(self) -> u32 {
        match self {
            Self::NodeX(nr) | Self::NodeY(nr) => nr,
        }
    }
}

/// Named like the plot of the coordinate.
impl std::fmt::Display for Parameter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NodeX(nr) => write!(f, "x{nr}"),
            Self::NodeY(nr) => write!(f, "y{nr}"),
        }
    }
}

/// Dimension that may take any value from `min` to `max`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Variable {
    pub of: Parameter,
    pub min: f64,
    pub max: f64,
}

/// What should be as small as possible over the whole motion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Aim {
    /// Largest absolute value of a formula.
    Peak(String),
    /// Root mean square of a formula.
    Rms(String),
    /// Largest value of a formula.
    Highest(String),
    /// Root mean square distance of points from the path of a node.
    Path { node: u32, points: Vec<[f64; 2]> },
}

/// An aim and its factor in the sum of all goals.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Goal {
    pub aim: Aim,
    pub weight: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Bound {
    AtMost,
    AtLeast,
}

/// Condition on a formula that must hold during the whole motion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limit {
    pub formula: String,
    pub bound: Bound,
    pub value: f64,
}

/// An optimization task. Its formulas are kept as text and may be wrong or
/// refer to deleted parts; that is reported when the optimization starts.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Study {
    pub variables: Vec<Variable>,
    pub goals: Vec<Goal>,
    pub limits: Vec<Limit>,
}

impl Study {
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    /// Whether every number can be saved.
    pub(crate) fn is_finite(&self) -> bool {
        let ranges = self.variables.iter().flat_map(|v| [v.min, v.max]);
        let points = self.goals.iter().flat_map(|g| match &g.aim {
            Aim::Path { points, .. } => points.as_slice(),
            _ => &[],
        });
        let weights = self.goals.iter().map(|g| g.weight);
        let limits = self.limits.iter().map(|l| l.value);
        ranges
            .chain(points.flatten().copied())
            .chain(weights)
            .chain(limits)
            .all(f64::is_finite)
    }

    /// Forgets a deleted node.
    pub(crate) fn remove_node(&mut self, nr: u32) {
        self.variables.retain(|v| v.of.node() != nr);
        self.goals
            .retain(|g| !matches!(g.aim, Aim::Path { node, .. } if node == nr));
    }
}

impl Sketch {
    pub fn parameter(&self, of: Parameter) -> Option<f64> {
        let node = self.node(of.node())?;
        Some(match of {
            Parameter::NodeX(_) => node.x,
            Parameter::NodeY(_) => node.y,
        })
    }

    /// Sets several dimensions together, so that nodes do not pass through
    /// positions in between.
    pub fn set_parameters(&mut self, values: &[(Parameter, f64)]) -> Result<(), EditError> {
        for (i, (of, _)) in values.iter().enumerate() {
            let nr = of.node();
            if values[..i].iter().any(|(p, _)| p.node() == nr) {
                continue;
            }
            let mut to = self.node(nr).ok_or(EditError::UnknownNode(nr))?.pos();
            for &(p, value) in values {
                match p {
                    Parameter::NodeX(n) if n == nr => to[0] = value,
                    Parameter::NodeY(n) if n == nr => to[1] = value,
                    _ => {}
                }
            }
            self.move_node(nr, to)?;
        }
        Ok(())
    }

    /// Changes the optimization task.
    pub fn edit_study(&mut self, f: impl FnOnce(&mut Study)) -> Result<(), EditError> {
        f(&mut self.study);
        Ok(())
    }
}
