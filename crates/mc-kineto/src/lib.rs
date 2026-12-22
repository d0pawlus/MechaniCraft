//! Quasi-static kinetostatics for planar mechanisms.
//!
//! This crate holds the load model (masses, inertias, gravity, external
//! forces and torques, springs, dampers and friction), the generalized force
//! vectors and the kinetostatic solver. Analysis is quasi-static: no time
//! integration is performed.

pub mod connector;
pub mod forces;
pub mod loads;
pub mod solve;

pub use solve::{ForceState, ForceTrajectory, KinetoError, StressLabel, kinetostatics};

pub use connector::{Between, Connector, ConnectorError, ConnectorLaw, Curve, Measure};
pub use forces::{applied_forces, inertia_forces};
pub use loads::{
    AngleInertia, AngleTorque, ElementInertia, ForceArg, ForceTable, Gravity, LoadError, Loads,
    NodalForce, NodeMass,
};
