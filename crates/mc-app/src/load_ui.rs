//! Properties of springs, dampers, friction, sensors, forces and torques.

use eframe::egui;
use mc_edit::{Between, Connector, ConnectorLaw, ForceBy, Selection};

use crate::app::ViewerApp;
use crate::edit_ui::{decimal, number};
use crate::table_ui::{Column, table};

const LAWS: [(&str, &str); 6] = [
    (
        "Sensor",
        "Measures without a force; see it in the plots of View.",
    ),
    ("Spring", "Force proportional to the extension."),
    (
        "Nonlinear spring",
        "Force from a table of the length, positive when it pulls.",
    ),
    (
        "Gas spring",
        "Pushes, and harder when compressed: force · (column / (column − compression))^exponent.",
    ),
    ("Damper", "Force proportional to the speed."),
    (
        "Friction",
        "Constant force against the motion. It does not depend on the contact force.",
    ),
];
const GAS_SPRING: usize = 3;

fn law_index(law: &ConnectorLaw) -> usize {
    match law {
        ConnectorLaw::Sensor => 0,
        ConnectorLaw::Spring { .. } => 1,
        ConnectorLaw::SpringCurve(_) => 2,
        ConnectorLaw::GasSpring { .. } => GAS_SPRING,
        ConnectorLaw::Damper { .. } => 4,
        ConnectorLaw::Friction { .. } => 5,
    }
}

/// Name of a connector in lists and headings.
fn title(c: &Connector) -> String {
    let name = LAWS[law_index(&c.law)].0;
    match c.between {
        Between::Nodes(_) => format!("{name} {}", c.nr),
        Between::Angles(_) => format!("Rotary {} {}", name.to_lowercase(), c.nr),
    }
}

impl ViewerApp {
    pub(crate) fn connector_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let sketch = self.editor.sketch();
        let Some(old) = sketch.connector(nr).cloned() else {
            return;
        };
        let rotary = matches!(old.between, Between::Angles(_));
        ui.strong(title(&old));
        match old.between {
            Between::Nodes([a, b]) => {
                let length = decimal(sketch.connector_length(nr));
                ui.label(format!("Nodes {a} and {b}, length {length} m"));
            }
            Between::Angles(_) => {
                ui.weak("Acts on the rotation since the start position.");
            }
        }
        let current = law_index(&old.law);
        let mut chosen = current;
        egui::ComboBox::from_label("Kind")
            .selected_text(LAWS[current].0)
            .show_ui(ui, |ui| {
                for (k, (name, hint)) in LAWS.iter().enumerate() {
                    if !(rotary && k == GAS_SPRING) {
                        ui.selectable_value(&mut chosen, k, *name)
                            .on_hover_text(*hint);
                    }
                }
            });
        if chosen != current {
            let law = sketch.default_law(nr, chosen);
            self.edit(|s| s.edit_connector(nr, |c| c.law = law));
            return;
        }
        let mut law = old.law;
        if law_fields(ui, &mut law, rotary) {
            self.edit_value(("connector", nr), |s| s.edit_connector(nr, |c| c.law = law));
        }
        self.delete_button(ui);
    }

    /// Buttons that select connectors, which may lie under a link or have no
    /// line of their own.
    pub(crate) fn connector_list(&mut self, ui: &mut egui::Ui, nrs: &[u32]) {
        for &nr in nrs {
            let Some(c) = self.editor.sketch().connector(nr) else {
                continue;
            };
            if ui.button(title(c)).clicked() {
                self.canvas.select(Some(Selection::Connector(nr)));
            }
        }
    }

    /// Rotary connectors of link `nr` and the joints that can get one.
    pub(crate) fn rotary_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let sketch = self.editor.sketch();
        let grounded = sketch.link(nr).is_some_and(|l| {
            let pinned = |&n| sketch.node(n).is_some_and(|n| n.fix_x && n.fix_y);
            l.nodes.iter().any(pinned)
        });
        let ground = grounded.then_some((None, "ground".to_owned()));
        let links = sketch.neighbours(nr).into_iter();
        let links = links.map(|(_, other)| (Some(other), format!("link {other}")));
        let places: Vec<_> = ground.into_iter().chain(links).collect();

        let nrs = sketch.connectors_of_link(nr);
        self.connector_list(ui, &nrs);
        if places.is_empty() {
            return;
        }
        ui.menu_button("Add rotary spring", |ui| {
            for (other, name) in places {
                if ui.button(format!("To {name}")).clicked() {
                    let result = self.editor.apply(|s| s.add_rotary_connector(nr, other));
                    if let Ok(new) = result {
                        self.canvas.select(Some(Selection::Connector(new)));
                    }
                    self.report(result.map(|_| ()));
                    ui.close();
                }
            }
        });
    }

    /// Forces on node `nr`.
    pub(crate) fn force_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let forces = self.editor.sketch().forces.iter().enumerate();
        let own: Vec<_> = forces.filter(|(_, f)| f.node == nr).collect();
        let own: Vec<_> = own.into_iter().map(|(i, f)| (i, f.clone())).collect();
        for (i, mut force) in own {
            ui.push_id(("force", i), |ui| {
                if self.load_header(ui, "Force") {
                    self.edit(|s| {
                        s.forces.remove(i);
                        Ok(())
                    });
                    return;
                }
                let by = self.argument(ui, &mut force.by);
                let columns = [
                    argument_column(force.by),
                    Column::new("Force [N]", 0.1),
                    Column::degrees("Direction [°]"),
                ];
                if table(ui, "rows", &mut force.rows, columns, 1) || by {
                    self.edit_value(("force", key(i)), |s| {
                        s.forces[i] = force;
                        Ok(())
                    });
                }
            });
        }
        if ui.button("Add force").clicked() {
            self.edit(|s| s.add_force(nr));
        }
    }

    /// Torques on link `nr`.
    pub(crate) fn torque_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let sketch = self.editor.sketch();
        let Some(link) = sketch.link(nr).copied() else {
            return;
        };
        let torques = sketch.torques.iter().enumerate();
        let own = torques.filter(|(_, t)| link.angles.contains(&t.angle));
        let own: Vec<_> = own.map(|(i, t)| (i, t.clone())).collect();
        for (i, mut torque) in own {
            ui.push_id(("torque", i), |ui| {
                if self.load_header(ui, "Torque") {
                    self.edit(|s| {
                        s.torques.remove(i);
                        Ok(())
                    });
                    return;
                }
                let by = self.argument(ui, &mut torque.by);
                let columns = [
                    argument_column(torque.by),
                    Column::new("Torque [N·m]", 0.01),
                ];
                if table(ui, "rows", &mut torque.rows, columns, 1) || by {
                    self.edit_value(("torque", key(i)), |s| {
                        s.torques[i] = torque;
                        Ok(())
                    });
                }
            });
        }
        if ui.button("Add torque").clicked() {
            self.edit(|s| s.add_torque(nr));
        }
    }

    /// Heading of a load; returns whether it should be removed.
    fn load_header(&self, ui: &mut egui::Ui, name: &str) -> bool {
        ui.horizontal(|ui| {
            ui.label(name);
            let hint = format!("Remove this {}", name.to_lowercase());
            ui.small_button("Remove").on_hover_text(hint).clicked()
        })
        .inner
    }

    /// Chooses what a table depends on; returns whether it changed.
    fn argument(&self, ui: &mut egui::Ui, by: &mut ForceBy) -> bool {
        let old = *by;
        egui::ComboBox::from_label("Depends on")
            .selected_text(argument_name(old))
            .show_ui(ui, |ui| {
                let nodes = self.editor.sketch().nodes.iter();
                let nodes = nodes.flat_map(|n| [ForceBy::NodeX(n.nr), ForceBy::NodeY(n.nr)]);
                for option in std::iter::once(ForceBy::Time).chain(nodes) {
                    ui.selectable_value(by, option, argument_name(option));
                }
            });
        *by != old
    }
}

fn key(i: usize) -> u32 {
    u32::try_from(i).unwrap_or(u32::MAX)
}

fn argument_name(by: ForceBy) -> String {
    match by {
        ForceBy::Time => "time".to_owned(),
        ForceBy::NodeX(n) => format!("x of node {n}"),
        ForceBy::NodeY(n) => format!("y of node {n}"),
    }
}

fn argument_column(by: ForceBy) -> Column {
    match by {
        ForceBy::Time => Column::new("t [s]", 0.01),
        ForceBy::NodeX(_) => Column::new("x [m]", 0.001),
        ForceBy::NodeY(_) => Column::new("y [m]", 0.001),
    }
}

/// Editable values of a law; returns whether one changed.
fn law_fields(ui: &mut egui::Ui, law: &mut ConnectorLaw, rotary: bool) -> bool {
    let mut changed = false;
    let mut field = |ui: &mut egui::Ui, name: &str, v: &mut f64, speed: f64, unit: &str| {
        if let Some(new) = number(ui, name, *v, speed, unit) {
            *v = new;
            changed = true;
        }
    };
    // Units between nodes, or between angles.
    let unit = |linear, angular| if rotary { angular } else { linear };
    let force_unit = unit(" N", " N·m");
    match law {
        ConnectorLaw::Sensor => {}
        ConnectorLaw::Spring { stiffness, free } => {
            let k = unit(" N/m", " N·m/rad");
            field(
                ui,
                "Stiffness",
                stiffness,
                0.01 * stiffness.abs().max(0.1),
                k,
            );
            if rotary {
                let mut degrees = free.to_degrees();
                field(ui, "Relaxed at", &mut degrees, 1.0, "°");
                if decimal(degrees) != decimal(free.to_degrees()) {
                    *free = degrees.to_radians();
                }
            } else {
                field(ui, "Free length", free, 0.001, " m");
            }
        }
        ConnectorLaw::SpringCurve(rows) => {
            let columns = if rotary {
                [
                    Column::degrees("Rotation [°]"),
                    Column::new("Torque [N·m]", 0.01),
                ]
            } else {
                [
                    Column::new("Length [m]", 0.001),
                    Column::new("Force [N]", 0.1),
                ]
            };
            return table(ui, "curve", rows, columns, 1);
        }
        ConnectorLaw::GasSpring {
            force,
            length,
            column,
            exponent,
        } => {
            field(ui, "Force", force, 0.5, " N");
            field(ui, "At length", length, 0.001, " m");
            field(ui, "Gas column", column, 0.001, " m");
            field(ui, "Exponent", exponent, 0.01, "");
        }
        ConnectorLaw::Damper { damping } => {
            let c = unit(" N·s/m", " N·m·s/rad");
            field(ui, "Damping", damping, 0.01 * damping.abs().max(0.1), c);
        }
        ConnectorLaw::Friction { force, speed } => {
            field(
                ui,
                "Friction",
                force,
                0.01 * force.abs().max(0.1),
                force_unit,
            );
            let v = unit(" m/s", " rad/s");
            field(ui, "Transition speed", speed, 1e-4, v);
        }
    }
    changed
}
