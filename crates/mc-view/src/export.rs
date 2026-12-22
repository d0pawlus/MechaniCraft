//! Results in formats that other programs read.

use std::fmt::Write;

use mc_dxf::{EXTRA_LAYER, Entity, Shape};

use crate::document::Document;
use crate::formula::Formula;

impl Document {
    /// The mechanism in `frame` as a DXF drawing in millimetres, with the path
    /// of node `path`. Everything but the links is on layers of its own that
    /// are not read back.
    pub fn dxf(&self, frame: usize, path: Option<u32>) -> String {
        let extra = |name: &str| format!("{EXTRA_LAYER}{name}");
        let mut entities = Vec::new();
        let mut add = |layer: String, shape| entities.push(Entity { layer, shape });
        for link in self.link_segments(frame) {
            add("LINKS".to_owned(), Shape::Line([link.p, link.q]));
        }
        for node in &self.scene.nodes {
            let layer = if node.fixed_x || node.fixed_y {
                "SUPPORTS"
            } else {
                "JOINTS"
            };
            if let Some(p) = self.node_position(frame, node.nr) {
                add(extra(layer), Shape::Point(p));
            }
        }
        for wheel in self.gears(frame).iter().flat_map(|g| &g.wheels) {
            let (center, radius) = (wheel.center, wheel.radius);
            add(extra("WHEELS"), Shape::Circle { center, radius });
        }
        for track in self.tracks(frame) {
            add(extra("TRACKS"), Shape::Polyline(track));
        }
        if let Some(nr) = path {
            add(extra("PATH"), Shape::Polyline(self.node_path(nr)));
        }
        mc_dxf::write(&entities)
    }

    /// Table with the time, every channel and those `formulas` that can be
    /// computed. A value that is missing because the analysis stopped early
    /// leaves its cell empty.
    pub fn csv(&self, formulas: &[String]) -> String {
        let results = self.results();
        let channels = results.channels().into_iter();
        let mut columns: Vec<(String, Vec<[f64; 2]>)> = channels
            .map(|c| (results.label(c), results.samples(c)))
            .collect();
        for text in formulas {
            let formula = Formula::parse(text).ok();
            if let Some(samples) = formula.and_then(|f| results.formula_samples(&f).ok()) {
                columns.push((quoted(text), samples));
            }
        }
        let mut out = String::from("t");
        for (name, _) in &columns {
            out.push(',');
            out.push_str(name);
        }
        out.push('\n');
        for (i, t) in self.times().into_iter().enumerate() {
            // Writing to a string cannot fail.
            let _ = write!(out, "{t:.12e}");
            for (_, samples) in &columns {
                out.push(',');
                if let Some([_, v]) = samples.get(i) {
                    let _ = write!(out, "{v:.12e}");
                }
            }
            out.push('\n');
        }
        out
    }
}

/// Text as one cell even if it holds commas.
fn quoted(text: &str) -> String {
    format!("\"{}\"", text.replace('"', "\"\""))
}
