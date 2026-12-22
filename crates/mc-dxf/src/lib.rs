//! A small part of the ASCII DXF format: straight lines in, simple drawings
//! out. Coordinates are in metres here and in millimetres in written files.
//!
//! A DXF file is a list of pairs of lines: a group code that says what follows,
//! and its value.

mod read;
mod write;

pub use read::{DxfError, Line, Lines, is_dxf, read};
pub use write::{Entity, Shape, write};

/// Layers with this prefix hold what is drawn around a mechanism, such as
/// paths. Reading leaves them out.
pub const EXTRA_LAYER: &str = "MCRAFT_";
