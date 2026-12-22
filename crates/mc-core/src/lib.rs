//! Planar mechanism kinematics core: model, builder and Newton solver.

pub mod model;
pub mod modes;
pub mod path;
pub mod solver;
pub mod system;

pub use model::*;
pub use modes::{ModeEval, ModeRole, element_modes, line_angle, mode_roles};
pub use path::Path;
pub use solver::{SolveError, State, Trajectory, analyze, check_start};
pub use system::{Assembly, Equation, ModeSystem};
