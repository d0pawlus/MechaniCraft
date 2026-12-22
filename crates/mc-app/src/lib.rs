//! MechaniCraft editor and viewer: an eframe shell around [`mc_edit`] and
//! [`mc_view`].
//!
//! All computation lives in those crates; this one only lays out widgets,
//! paints the mechanism and gets files in and out.

mod app;
mod canvas;
mod edit_ui;
mod files;
mod gear_ui;
mod load_ui;
#[cfg(target_os = "macos")]
pub mod macos;
mod motion_ui;
mod optimize_ui;
mod table_ui;
mod track_ui;
mod view_ui;
#[cfg(target_arch = "wasm32")]
mod web;
mod wizard_ui;

pub use app::ViewerApp;
