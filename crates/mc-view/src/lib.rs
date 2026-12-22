//! GUI-independent view model for MechaniCraft.
//!
//! Everything the viewer shows is computed here so it can be tested without a
//! window: loading a project ([`load`]), scene geometry per frame
//! ([`Document::link_segments`]), playback ([`Playback`]), plot channels
//! ([`Document::channels`], [`Document::samples`]) and node paths
//! ([`Document::node_path`]).

mod channels;
mod curves;
mod document;
mod export;
mod formula;
mod gears;
mod playback;
mod scene;
mod tracks;
mod transform;

pub use channels::{Channel, Derivative, Quantity, Results};
pub use curves::{Centrodes, Hodograph, Pieces};
pub use document::{Document, Imported, LoadError, load, read_sam};
pub use formula::{Formula, FormulaError, segment_distance};
pub use gears::{BeltKind, GearPose, WheelPose};
pub use playback::Playback;
pub use scene::{Bounds, LinkKind, LinkSegment, Scene, SceneLink, SceneNode};
pub use transform::{Camera, ViewTransform};
