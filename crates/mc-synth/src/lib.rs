//! Wizards that design linkages from requirements.
//!
//! Each one returns a [`Design`]: a sketch that moves, and notes about
//! requirements that it does not meet.

mod four_bar;
mod function;
mod line;
mod positions;
mod vector;

pub use four_bar::{FourBar, Kind, Lengths, four_bar};
pub use function::angle_function;
pub use line::{LineLinkage, straight_line};
pub use positions::{Pivots, Pose, three_positions};

use mc_edit::{EditError, Sketch};
use thiserror::Error;

/// Result of a wizard.
#[derive(Debug, Clone, PartialEq)]
pub struct Design {
    pub sketch: Sketch,
    /// Node whose path is of interest.
    pub traced: Option<u32>,
    /// Properties, and requirements that are not met.
    pub notes: Vec<String>,
}

/// Requirements that no linkage meets.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum SynthError {
    #[error("lengths must be above zero")]
    BadLength,
    #[error("the links do not reach each other")]
    CannotAssemble,
    #[error("values must be finite numbers")]
    NotFinite,
    #[error("joint {0} would be infinitely far away: move it or change a position")]
    OnALine(&'static str),
    #[error("no four-bar linkage gives these angles")]
    NoFunction,
    #[error(transparent)]
    Sketch(#[from] EditError),
}
