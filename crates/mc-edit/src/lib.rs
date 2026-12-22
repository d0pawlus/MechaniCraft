//! GUI-independent mechanism editor for MechaniCraft.
//!
//! A [`Sketch`] is the editable form of a project: numbered nodes, links and
//! drives that may still be unfinished. [`Editor`] adds undo and redo,
//! [`Canvas`] turns pointer events into edits, and [`to_json`] and
//! [`from_json`] read and write `.mcraft` files.

mod canvas;
mod editor;
mod format;
mod ops;
mod sketch;

pub use canvas::{Canvas, Selection, Snap, Tool};
pub use editor::{Editor, MergeKey};
pub use format::{FormatError, from_json, to_json};
pub use ops::{Drive, DriveKind, End};
pub use sketch::{
    Angle, Coupling, EditError, Force, ForceBy, Gravity, Input, Law, Link, LinkShape, MAX_PARTS,
    MAX_STEPS, Node, Sketch, Status, Step,
};
