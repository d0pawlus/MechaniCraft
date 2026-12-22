//! Optimization of the dimensions of a mechanism.
//!
//! [`Problem`] rates designs of a sketch by its [`Study`](mc_edit::Study),
//! [`Search`] proposes designs to rate, and [`Optimizer`] runs both one design
//! at a time, so that a user interface can do other work in between.

mod optimizer;
mod problem;
mod search;

pub use optimizer::Optimizer;
pub use problem::{Problem, ProblemError, node_path, path_deviation};
pub use search::{Method, Score, Search};
