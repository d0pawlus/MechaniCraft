//! Properties of a drive: the parts of its motion and their laws.

use eframe::egui;
use egui_plot::{Line, Plot};
use mc_edit::{Drive, DriveKind, Law, MAX_STEPS, Step};

use crate::app::{Command, ViewerApp};
use crate::edit_ui::{decimal, number};
use crate::files::Wanted;

/// Height of the preview in points.
const PREVIEW_HEIGHT: f32 = 90.0;
/// Points drawn in the preview.
const PREVIEW_POINTS: u32 = 200;
const DEFAULT_RAMP: f64 = 0.25;

const LAWS: [(&str, &str); 7] = [
    ("Constant speed", "Starts and stops with a jolt."),
    (
        "Harmonic",
        "Half a cosine wave: at rest at both ends, acceleration jumps there.",
    ),
    (
        "Cycloidal",
        "Sinusoidal acceleration: velocity and acceleration are zero at both ends.",
    ),
    (
        "Polynomial 3-4-5",
        "Polynomial of degree 5: velocity and acceleration are zero at both ends.",
    ),
    (
        "Trapezoidal speed",
        "Constant acceleration, constant speed, constant deceleration.",
    ),
    (
        "Spline",
        "Smooth curve through points, at rest at both ends.",
    ),
    (
        "Motion file",
        "Text file with columns t u v a, or t u, in seconds, metres and radians.",
    ),
];

/// Index into [`LAWS`].
fn law_index(law: &Law) -> usize {
    match law {
        Law::Linear => 0,
        Law::Harmonic => 1,
        Law::Cycloidal => 2,
        Law::Polynomial => 3,
        Law::Trapezoidal { .. } => 4,
        Law::Spline(_) => 5,
        Law::Table(_) => 6,
    }
}

/// Law to start with when entry `index` of [`LAWS`] is chosen; `None` for the
/// motion file, which has to be opened first.
fn new_law(index: usize) -> Option<Law> {
    Some(match index {
        0 => Law::Linear,
        1 => Law::Harmonic,
        2 => Law::Cycloidal,
        3 => Law::Polynomial,
        4 => Law::Trapezoidal { ramp: DEFAULT_RAMP },
        5 => Law::Spline(vec![[0.0, 0.0], [0.5, 0.5], [1.0, 1.0]]),
        _ => return None,
    })
}

impl ViewerApp {
    pub(crate) fn drive_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let Some(drive) = self.editor.sketch().drive_of(nr) else {
            if ui.button("Add drive").clicked() {
                self.edit(|s| s.add_drive(nr).map(|_| ()));
            }
            return;
        };
        let sketch = self.editor.sketch();
        let motion = sketch
            .inputs
            .iter()
            .find(|i| i.element == drive.element)
            .map(|i| i.motion.clone())
            .unwrap_or_default();
        ui.strong("Drive");
        self.preview(ui, drive);
        let parts = motion.len();
        for (i, step) in motion.into_iter().enumerate() {
            ui.push_id(i, |ui| self.part(ui, drive, i, step, parts > 1));
        }
        if ui
            .button("Add part")
            .on_hover_text("Continue the motion, e.g. with a dwell or a return.")
            .clicked()
        {
            self.edit(mc_edit::Sketch::add_part);
        }
        if self.editor.sketch().inputs.len() > 1 {
            ui.weak("Parts, durations and steps are shared by all drives.");
        }
        if ui.button("Remove drive").clicked() {
            self.edit(|s| s.remove_drive(nr));
        }
    }

    /// Fields of one part of the motion.
    fn part(&mut self, ui: &mut egui::Ui, drive: Drive, i: usize, step: Step, several: bool) {
        if several {
            ui.horizontal(|ui| {
                ui.label(format!("Part {}", i + 1));
                if ui.small_button("Remove").clicked() {
                    self.edit(|s| s.remove_part(i));
                }
            });
        }
        let current = law_index(&step.law);
        let mut chosen = current;
        egui::ComboBox::from_label("Law")
            .selected_text(LAWS[current].0)
            .show_ui(ui, |ui| {
                for (k, (name, hint)) in LAWS.iter().enumerate() {
                    ui.selectable_value(&mut chosen, k, *name)
                        .on_hover_text(*hint);
                }
            });
        let element = drive.element;
        let load = matches!(step.law, Law::Table(_)) && ui.button("Load another…").clicked();
        if load || chosen != current {
            match new_law(chosen).filter(|_| !load) {
                Some(law) => self.edit(|s| s.set_step(element, i, Step { law, ..step })),
                None => self.queue(Command::Load(Wanted::Motion { element, part: i }), ui.ctx()),
            }
            return;
        }
        if let Some(step) = fields(ui, drive.kind, step) {
            let part = u32::try_from(i).unwrap_or(u32::MAX);
            self.edit_value(("motion", part), |s| s.set_step(element, i, step));
        }
    }

    /// Small plot of the position over the whole motion.
    fn preview(&self, ui: &mut egui::Ui, drive: Drive) {
        let Ok(project) = self.editor.sketch().compile() else {
            return;
        };
        let inputs = &project.mechanism.inputs;
        let Some(input) = inputs.iter().find(|i| i.element_nr == drive.element) else {
            return;
        };
        let end = input.law.duration();
        let points: Vec<[f64; 2]> = (0..=PREVIEW_POINTS)
            .map(|k| {
                let t = end * f64::from(k) / f64::from(PREVIEW_POINTS);
                let u = input.law.eval(t).0;
                [
                    t,
                    if drive.kind == DriveKind::Rotation {
                        u.to_degrees()
                    } else {
                        u
                    },
                ]
            })
            .collect();
        Plot::new("motion_preview")
            .height(PREVIEW_HEIGHT)
            .show_axes([false, true])
            .allow_drag(false)
            .allow_zoom(false)
            .allow_scroll(false)
            .allow_boxed_zoom(false)
            .show(ui, |plot| plot.line(Line::new("motion", points)));
    }
}

/// Editable values of a part; returns the new part when one changed.
fn fields(ui: &mut egui::Ui, kind: DriveKind, mut step: Step) -> Option<Step> {
    let mut changed = false;
    let mut set = |target: &mut f64, value: Option<f64>| {
        if let Some(v) = value {
            *target = v;
            changed = true;
        }
    };
    let travel = match kind {
        // A motion file is in SI units, and its factor is usually 1.
        _ if matches!(step.law, Law::Table(_)) => number(ui, "Factor", step.travel, 0.01, ""),
        DriveKind::Rotation => {
            number(ui, "Turn", step.travel.to_degrees(), 1.0, "°").map(f64::to_radians)
        }
        DriveKind::Length => number(ui, "Stroke", step.travel, 0.001, " m"),
    };
    set(&mut step.travel, travel);
    let duration = number(ui, "Duration", step.duration, 0.01, " s");
    set(&mut step.duration, duration);
    match &mut step.law {
        Law::Trapezoidal { ramp } => {
            let new = number(ui, "Acceleration part", *ramp, 0.01, "");
            set(ramp, new.map(|r| r.clamp(0.01, 0.5)));
        }
        Law::Table(rows) => {
            ui.weak(format!("{} samples", rows.len()));
        }
        _ => {}
    }
    if let Some(n) = number(ui, "Steps", f64::from(step.steps), 1.0, "") {
        // In range after the clamp, so the cast is exact.
        step.steps = n.round().clamp(1.0, f64::from(MAX_STEPS)) as u32;
        changed = true;
    }
    if let Law::Spline(points) = &mut step.law {
        changed |= spline_points(ui, points);
    }
    changed.then_some(step)
}

/// Table of spline points; returns whether it changed.
fn spline_points(ui: &mut egui::Ui, points: &mut Vec<[f64; 2]>) -> bool {
    let mut changed = false;
    let mut remove = None;
    ui.weak("Points: time and part of the travel");
    egui::Grid::new("spline").num_columns(3).show(ui, |ui| {
        for i in 0..points.len() {
            for axis in 0..2 {
                let old = points[i][axis];
                let mut new = old;
                // Times stay in order.
                let range = if axis == 0 {
                    let before = i.checked_sub(1).map_or(f64::MIN, |k| points[k][0]);
                    let after = points.get(i + 1).map_or(f64::MAX, |p| p[0]);
                    before..=after
                } else {
                    f64::MIN..=f64::MAX
                };
                ui.add(
                    egui::DragValue::new(&mut new)
                        .speed(0.01)
                        .range(range)
                        .update_while_editing(false)
                        .custom_formatter(|v, _| decimal(v)),
                );
                if decimal(new) != decimal(old) {
                    points[i][axis] = new;
                    changed = true;
                }
            }
            if points.len() > 2 && ui.small_button("−").on_hover_text("Remove point").clicked() {
                remove = Some(i);
            }
            ui.end_row();
        }
    });
    if let Some(i) = remove {
        points.remove(i);
        changed = true;
    }
    if ui.small_button("Add point").clicked() {
        add_point(points);
        changed = true;
    }
    changed
}

/// Splits the longest interval in the middle.
fn add_point(points: &mut Vec<[f64; 2]>) {
    let length = |i: &usize| points[i + 1][0] - points[*i][0];
    let widest = (0..points.len().saturating_sub(1)).max_by(|a, b| length(a).total_cmp(&length(b)));
    if let Some(i) = widest {
        let (p, q) = (points[i], points[i + 1]);
        points.insert(i + 1, [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_points_split_the_longest_interval() {
        let mut points = vec![[0.0, 0.0], [0.4, 1.0], [1.0, 0.0]];
        add_point(&mut points);
        assert_eq!(points[2], [0.7, 0.5]);
        assert_eq!(points.len(), 4);
    }

    #[test]
    fn every_law_can_be_chosen_and_recognised() {
        for i in 0..LAWS.len() - 1 {
            assert_eq!(law_index(&new_law(i).unwrap()), i);
        }
        assert_eq!(new_law(LAWS.len() - 1), None);
    }
}
