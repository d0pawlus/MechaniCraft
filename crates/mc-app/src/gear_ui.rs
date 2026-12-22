//! Properties of gears, belts and racks.

use eframe::egui;
use mc_edit::{Gear, Mesh, Selection, Shaft};

use crate::app::ViewerApp;
use crate::edit_ui::{decimal, number};

/// Name of a gear in lists and headings.
fn title(g: &Gear) -> String {
    let name = match g.mesh {
        Mesh::Gear { .. } => "Gears",
        Mesh::Belt { .. } => "Belt",
        Mesh::Rack { .. } => "Rack",
    };
    format!("{name} {}", g.nr)
}

fn shaft_name(shaft: Shaft) -> String {
    match shaft {
        Shaft::Ground => "held still".to_owned(),
        Shaft::Free => "on its own".to_owned(),
        Shaft::Link(nr) => format!("with link {nr}"),
        Shaft::Gear(nr) => format!("with gear {nr}"),
    }
}

impl ViewerApp {
    pub(crate) fn gear_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let sketch = self.editor.sketch();
        let Some(gear) = sketch.gear(nr).copied() else {
            return;
        };
        ui.strong(title(&gear));
        if let Mesh::Rack { link } = gear.mesh {
            ui.label(format!("Rolls on link {link}"));
        }
        let circles = sketch.gear_circles(nr);
        let is_belt = matches!(gear.mesh, Mesh::Belt { .. });
        if !matches!(gear.mesh, Mesh::Rack { .. }) {
            let mut belt = is_belt;
            let name = |belt| if belt { "Belt" } else { "Gears" };
            egui::ComboBox::from_label("Kind")
                .selected_text(name(belt))
                .show_ui(ui, |ui| {
                    for option in [false, true] {
                        ui.selectable_value(&mut belt, option, name(option));
                    }
                });
            if belt != is_belt {
                self.edit(|s| s.set_belt(nr, belt));
                return;
            }
        }

        let mut mesh = gear.mesh;
        if mesh_fields(ui, &mut mesh, gear.wheel.node) {
            self.edit_value(("gear", nr), |s| s.edit_gear(nr, |g| g.mesh = mesh));
        }
        for (i, wheel) in gear.wheels().into_iter().enumerate() {
            if !is_belt && let Some((_, r)) = circles.get(i) {
                ui.label(format!("Radius at node {}: {} m", wheel.node, decimal(*r)));
            }
            self.shaft_choice(ui, nr, i, wheel.node);
            let label = format!("Inertia at node {}", wheel.node);
            if let Some(j) = number(ui, label, gear.inertia[i], 0.001, " kg·m²") {
                self.edit_value(("wheel inertia", nr), |s| {
                    s.edit_gear(nr, |g| g.inertia[i] = j)
                });
            }
            let sketch = self.editor.sketch();
            // Wheels of a link are driven with the link.
            if matches!(sketch.shaft(nr, i), Some(Shaft::Free | Shaft::Gear(_))) {
                let drive = sketch.drive_of_wheel(nr, i);
                let text = format!("Add drive at node {}", wheel.node);
                ui.push_id(i, |ui| {
                    self.drive_panel(ui, drive, &text, |s| s.add_wheel_drive(nr, i));
                });
            }
            ui.separator();
        }
        ui.weak("Links or supports have to keep the distance of the centres.");
        self.delete_button(ui);
    }

    /// Chooses what wheel `index` of gear `nr` turns with.
    fn shaft_choice(&mut self, ui: &mut egui::Ui, nr: u32, index: usize, node: u32) {
        let sketch = self.editor.sketch();
        let Some(current) = sketch.shaft(nr, index) else {
            return;
        };
        let options = sketch.shafts(nr, index);
        let mut chosen = current;
        egui::ComboBox::from_label(format!("Wheel at node {node}"))
            .selected_text(shaft_name(current))
            .show_ui(ui, |ui| {
                for option in options {
                    ui.selectable_value(&mut chosen, option, shaft_name(option));
                }
            });
        if chosen != current {
            self.edit(|s| s.set_shaft(nr, index, chosen));
        }
    }

    /// Buttons that select gears, whose rims may lie under a link.
    pub(crate) fn gear_list(&mut self, ui: &mut egui::Ui, nrs: &[u32]) {
        for &nr in nrs {
            let Some(g) = self.editor.sketch().gear(nr) else {
                continue;
            };
            if ui.button(title(g)).clicked() {
                self.canvas.select(Some(Selection::Gear(nr)));
            }
        }
    }
}

/// Editable values of a mesh; returns whether one changed.
fn mesh_fields(ui: &mut egui::Ui, mesh: &mut Mesh, first: u32) -> bool {
    let mut changed = false;
    match mesh {
        Mesh::Gear {
            wheel,
            teeth,
            internal,
        } => {
            for (z, node) in teeth.iter_mut().zip([first, wheel.node]) {
                let label = format!("Teeth at node {node}");
                if let Some(new) = number(ui, label, *z, 0.1, "") {
                    let new = new.round().max(1.0);
                    changed |= new != *z;
                    *z = new;
                }
            }
            let inside = ui
                .checkbox(internal, "One gear inside the other")
                .on_hover_text("The gear with more teeth becomes a ring.");
            if inside.changed() {
                // Equal gears do not fit into each other.
                if *internal && teeth[0] == teeth[1] {
                    teeth[0] *= 2.0;
                }
                changed = true;
            }
        }
        Mesh::Belt {
            wheel,
            radii,
            crossed,
        } => {
            for (r, node) in radii.iter_mut().zip([first, wheel.node]) {
                let label = format!("Radius at node {node}");
                if let Some(new) = number(ui, label, *r, 0.001, " m")
                    && new > 0.0
                {
                    *r = new;
                    changed = true;
                }
            }
            changed |= ui
                .checkbox(crossed, "Crossed")
                .on_hover_text("Turns the wheels against each other.")
                .changed();
        }
        Mesh::Rack { .. } => {}
    }
    changed
}
