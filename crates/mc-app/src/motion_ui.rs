//! Properties of a drive: the parts of its motion and their laws.

use eframe::egui;
use egui_plot::{Line, Plot};
use mc_edit::{Drive, DriveKind, EditError, Law, MAX_STEPS, Sketch, Step};

use crate::app::{Command, ViewerApp};
use crate::edit_ui::number;
use crate::files::Wanted;
use crate::table_ui::{Column, table};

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
    /// Properties of `drive`, or a button that adds one with `add`.
    pub(crate) fn drive_panel(
        &mut self,
        ui: &mut egui::Ui,
        drive: Option<Drive>,
        add_text: &str,
        add: impl FnOnce(&mut Sketch) -> Result<Drive, EditError>,
    ) {
        let Some(drive) = drive else {
            if ui.button(add_text).clicked() {
                self.edit(|s| add(s).map(|_| ()));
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
            self.edit(Sketch::add_part);
        }
        if self.editor.sketch().inputs.len() > 1 {
            ui.weak("Parts, durations and steps are shared by all drives.");
        }
        if ui.button("Remove drive").clicked() {
            self.edit(|s| {
                s.remove_motion(drive);
                Ok(())
            });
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
        let columns = [
            Column::new("Time", 0.01),
            Column::new("Part of travel", 0.01),
        ];
        changed |= table(ui, "spline", points, columns, 2);
    }
    changed.then_some(step)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_law_can_be_chosen_and_recognised() {
        for i in 0..LAWS.len() - 1 {
            assert_eq!(law_index(&new_law(i).unwrap()), i);
        }
        assert_eq!(new_law(LAWS.len() - 1), None);
    }
}
