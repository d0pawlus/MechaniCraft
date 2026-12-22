//! Window with the wizards: requirements on the left, the linkage on the right.

use eframe::egui::{self, Sense, Stroke, vec2};
use mc_opt::node_path;
use mc_synth::{
    Design, Lengths, LineLinkage, Pivots, Pose, SynthError, angle_function, four_bar,
    straight_line, three_positions,
};
use mc_view::{Bounds, Camera};

use crate::app::{Command, ViewerApp};
use crate::canvas;
use crate::edit_ui::{number, paint_sketch};
use crate::optimize_ui::paint_target;
use crate::table_ui::cell;

const PREVIEW: egui::Vec2 = vec2(340.0, 340.0);
const FIELDS_WIDTH: f32 = 270.0;
const PREVIEW_MARGIN: f64 = 24.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    FourBar,
    Positions,
    Function,
    Line,
}

impl Kind {
    const ALL: [(Self, &str); 4] = [
        (Self::FourBar, "Four-bar linkage"),
        (Self::Positions, "Three positions"),
        (Self::Function, "Angle function"),
        (Self::Line, "Straight line"),
    ];

    fn name(self) -> &'static str {
        Self::ALL.iter().find(|k| k.0 == self).map_or("", |k| k.1)
    }
}

/// What the linkage should do. Angles are in degrees, as typed.
#[derive(Debug, Clone, PartialEq)]
struct Inputs {
    kind: Kind,
    lengths: Lengths,
    crossed: bool,
    tracer: [f64; 2],
    /// `x`, `y` and angle of the body.
    poses: [[f64; 3]; 3],
    choose_supports: bool,
    joints: [[f64; 2]; 2],
    supports: [[f64; 2]; 2],
    ground: f64,
    pairs: [[f64; 2]; 3],
    line: LineLinkage,
    line_length: f64,
}

impl Default for Inputs {
    fn default() -> Self {
        Self {
            kind: Kind::FourBar,
            lengths: Lengths {
                ground: 0.4,
                crank: 0.1,
                coupler: 0.35,
                rocker: 0.25,
            },
            crossed: false,
            tracer: [0.5, 0.3],
            poses: [[0.06, 0.32, 23.0], [-0.03, 0.27, 23.0], [-0.07, 0.15, 39.0]],
            choose_supports: false,
            joints: [[0.0, 0.1], [0.32, 0.24]],
            supports: [[0.0, 0.0], [0.4, 0.0]],
            ground: 0.4,
            pairs: [[90.0, 108.0], [150.0, 131.0], [225.0, 143.0]],
            line: LineLinkage::Watt,
            line_length: 0.2,
        }
    }
}

impl Inputs {
    fn name(&self) -> &'static str {
        match self.kind {
            Kind::Line => self.line.name(),
            kind => kind.name(),
        }
    }

    fn design(&self) -> Result<Design, SynthError> {
        match self.kind {
            Kind::FourBar => four_bar(self.lengths, self.crossed, Some(self.tracer)),
            Kind::Positions => {
                let poses = self.poses.map(|[x, y, angle]| Pose {
                    at: [x, y],
                    angle: angle.to_radians(),
                });
                let pivots = if self.choose_supports {
                    Pivots::Ground(self.supports)
                } else {
                    Pivots::Moving(self.joints)
                };
                three_positions(poses, pivots)
            }
            Kind::Function => {
                angle_function(self.ground, self.pairs.map(|p| p.map(f64::to_radians)))
            }
            Kind::Line => straight_line(self.line, self.line_length),
        }
    }

    /// Points that the linkage should pass.
    fn targets(&self) -> Vec<[f64; 2]> {
        match self.kind {
            Kind::Positions => self.poses.iter().map(|p| [p[0], p[1]]).collect(),
            _ => Vec::new(),
        }
    }
}

struct Preview {
    /// What it was made for.
    inputs: Inputs,
    result: Result<Design, String>,
    path: Vec<[f64; 2]>,
}

impl Preview {
    fn new(inputs: &Inputs) -> Self {
        let result = inputs.design().map_err(|e| e.to_string());
        let path = match &result {
            Ok(Design {
                sketch,
                traced: Some(nr),
                ..
            }) => node_path(sketch, *nr),
            _ => Vec::new(),
        };
        Self {
            inputs: inputs.clone(),
            result,
            path,
        }
    }
}

/// State of the window; what was typed stays when it is closed.
#[derive(Default)]
pub(crate) struct Wizard {
    pub(crate) open: bool,
    inputs: Inputs,
    preview: Option<Preview>,
}

impl Wizard {
    /// Name and linkage for the current requirements.
    pub(crate) fn design(&self) -> Option<(&'static str, Design)> {
        let preview = self.preview.as_ref()?;
        let design = preview.result.as_ref().ok()?;
        Some((preview.inputs.name(), design.clone()))
    }

    #[cfg(test)]
    pub(crate) fn notes(&self) -> Result<Vec<String>, String> {
        let preview = self.preview.as_ref().expect("the window is open");
        preview.result.clone().map(|d| d.notes)
    }
}

impl ViewerApp {
    pub(crate) fn wizard_window(&mut self, ctx: &egui::Context) {
        if !self.wizard.open {
            return;
        }
        let (mut create, mut cancel) = (false, false);
        let modal = egui::Modal::new(egui::Id::unique("wizard")).show(ctx, |ui| {
            ui.heading("Design a linkage");
            let height = ctx.content_rect().height() - 120.0;
            egui::ScrollArea::vertical()
                .max_height(height)
                .show(ui, |ui| self.wizard.show(ui));
            ui.separator();
            ui.horizontal(|ui| {
                let button = egui::Button::new("Create project");
                create = ui
                    .add_enabled(self.wizard.design().is_some(), button)
                    .clicked();
                cancel = ui.button("Cancel").clicked();
            });
        });
        if create {
            self.queue(Command::CreateDesign, ctx);
        } else if cancel || modal.should_close() {
            self.wizard.open = false;
        }
    }
}

impl Wizard {
    fn show(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            for (kind, name) in Kind::ALL {
                ui.selectable_value(&mut self.inputs.kind, kind, name);
            }
        });
        ui.separator();
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width(FIELDS_WIDTH);
                fields(ui, &mut self.inputs);
                let current = self.preview.as_ref().map(|p| &p.inputs);
                if current != Some(&self.inputs) {
                    self.preview = Some(Preview::new(&self.inputs));
                }
                ui.separator();
                match self.preview.as_ref().map(|p| &p.result) {
                    Some(Ok(design)) => {
                        if self.inputs.kind == Kind::Positions && design.notes.is_empty() {
                            ui.label("All three positions are reached.");
                        }
                        for note in &design.notes {
                            ui.label(note);
                        }
                    }
                    Some(Err(why)) => {
                        ui.colored_label(ui.visuals().error_fg_color, why);
                    }
                    None => {}
                }
            });
            if let Some(preview) = &self.preview {
                paint_preview(ui, preview);
            }
        });
    }
}

fn fields(ui: &mut egui::Ui, inputs: &mut Inputs) {
    match inputs.kind {
        Kind::FourBar => {
            let l = &mut inputs.lengths;
            for (name, value) in [
                ("Ground", &mut l.ground),
                ("Crank", &mut l.crank),
                ("Coupler", &mut l.coupler),
                ("Rocker", &mut l.rocker),
            ] {
                edit(ui, name, value, " m");
            }
            ui.checkbox(&mut inputs.crossed, "Crossed");
            ui.label("Point on the coupler, in coupler lengths");
            edit(ui, "along", &mut inputs.tracer[0], "");
            edit(ui, "across", &mut inputs.tracer[1], "");
        }
        Kind::Positions => {
            ui.label("Positions of a point of the body, and the direction of the body");
            grid(
                ui,
                "poses",
                ["x [m]", "y [m]", "angle [°]"],
                &mut inputs.poses,
            );
            ui.horizontal(|ui| {
                ui.radio_value(&mut inputs.choose_supports, false, "Choose joints");
                ui.radio_value(&mut inputs.choose_supports, true, "Choose supports");
            });
            if inputs.choose_supports {
                ui.label("Joints on the ground");
                grid(ui, "supports", ["x [m]", "y [m]"], &mut inputs.supports);
            } else {
                ui.label("Joints on the body, where they are in the first position");
                grid(ui, "joints", ["x [m]", "y [m]"], &mut inputs.joints);
            }
        }
        Kind::Function => {
            edit(ui, "Ground", &mut inputs.ground, " m");
            ui.label("Angles of both links from the ground line");
            grid(ui, "pairs", ["crank [°]", "output [°]"], &mut inputs.pairs);
        }
        Kind::Line => {
            for kind in LineLinkage::ALL {
                ui.radio_value(&mut inputs.line, kind, kind.name());
            }
            edit(ui, "Length of the line", &mut inputs.line_length, " m");
        }
    }
}

fn edit(ui: &mut egui::Ui, name: &str, value: &mut f64, unit: &str) {
    if let Some(new) = number(ui, name, *value, 0.001, unit) {
        *value = new;
    }
}

/// Table with a fixed number of rows. Columns named with `°` hold degrees.
fn grid<const N: usize>(ui: &mut egui::Ui, id: &str, names: [&str; N], rows: &mut [[f64; N]]) {
    egui::Grid::new(id).num_columns(N).show(ui, |ui| {
        for name in names {
            ui.weak(name);
        }
        ui.end_row();
        for row in rows {
            for (value, name) in row.iter_mut().zip(names) {
                let speed = if name.contains('°') { 0.5 } else { 0.001 };
                if let Some(new) = cell(ui, *value, speed) {
                    *value = new;
                }
            }
            ui.end_row();
        }
    });
}

fn paint_preview(ui: &mut egui::Ui, preview: &Preview) {
    let (response, painter) = ui.allocate_painter(PREVIEW, Sense::hover());
    painter.rect_filled(response.rect, 4.0, ui.visuals().extreme_bg_color);
    let Ok(design) = &preview.result else {
        return;
    };
    let targets = preview.inputs.targets();
    let nodes = design.sketch.nodes.iter().map(|n| n.pos());
    let points = nodes.chain(preview.path.iter().copied());
    let bounds = Bounds::around(points.chain(targets.iter().copied()));
    let (origin, size) = canvas::area(response.rect);
    let transform = Camera::fit(bounds, size, PREVIEW_MARGIN).transform(origin, size);
    let pos = |p| canvas::to_pos(&transform, p);
    let accent = ui.visuals().hyperlink_color;
    let path = preview.path.iter().map(|&p| pos(p)).collect();
    painter.line(path, Stroke::new(1.5, accent));
    let color = ui.visuals().strong_text_color();
    paint_sketch(ui, &painter, &design.sketch, None, color, pos);
    for p in targets {
        paint_target(&painter, pos(p), accent);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_wizard_starts_with_requirements_that_are_met() {
        for (kind, name) in Kind::ALL {
            for choose_supports in [false, true] {
                let inputs = Inputs {
                    kind,
                    choose_supports,
                    ..Inputs::default()
                };
                let preview = Preview::new(&inputs);
                let notes = preview.result.expect(name).notes;
                assert!(
                    notes.iter().all(|n| !n.contains("not reached")),
                    "{notes:?}"
                );
                assert!(preview.path.len() > 100, "{name}");
            }
        }
    }
}
