//! Properties of curves that guide a node.

use eframe::egui;
use mc_edit::Selection;

use crate::app::ViewerApp;
use crate::edit_ui::decimal;

impl ViewerApp {
    pub(crate) fn track_panel(&mut self, ui: &mut egui::Ui, nr: u32) {
        let sketch = self.editor.sketch();
        let Some(track) = sketch.track(nr) else {
            return;
        };
        let (node, old, first) = (track.node, track.body, track.before.len());
        let points = sketch.track_points(nr);
        // A link that ends at the node would block it.
        let links = sketch.links.iter().filter(|l| !l.nodes.contains(&node));
        let bodies = std::iter::once(None).chain(links.map(|l| Some(l.nr)));

        ui.strong(format!("Track {nr}"));
        ui.label(format!("Guides node {node}"));
        let name = |body: Option<u32>| body.map_or("ground".to_owned(), |l| format!("link {l}"));
        let mut body = old;
        egui::ComboBox::from_label("Fixed to")
            .selected_text(name(old))
            .show_ui(ui, |ui| {
                for option in bodies {
                    ui.selectable_value(&mut body, option, name(option));
                }
            });
        if body != old {
            self.edit(|s| s.edit_track(nr, |t| t.body = body));
        }

        let mut moved = None;
        let mut removed = None;
        egui::Grid::new("points").num_columns(3).show(ui, |ui| {
            ui.weak("x [m]");
            ui.weak("y [m]");
            ui.end_row();
            for (i, p) in points.iter().enumerate() {
                if i == first {
                    ui.weak(decimal(p[0]));
                    ui.weak(decimal(p[1]));
                    ui.weak(format!("node {node}"));
                    ui.end_row();
                    continue;
                }
                let mut new = *p;
                for v in &mut new {
                    ui.add(
                        egui::DragValue::new(v)
                            .speed(0.001)
                            .update_while_editing(false)
                            .custom_formatter(|v, _| decimal(v)),
                    );
                }
                if new.map(decimal) != p.map(decimal) {
                    moved = Some((i, new));
                }
                let remove = ui.small_button("−").on_hover_text("Remove point");
                if points.len() > 2 && remove.clicked() {
                    removed = Some(i);
                }
                ui.end_row();
            }
        });
        if let Some((i, to)) = moved {
            self.edit_value(("track point", nr), |s| s.move_track_point(nr, i, to));
        }
        if let Some(i) = removed {
            self.edit(|s| s.remove_track_point(nr, i));
        }
        ui.horizontal(|ui| {
            for (text, at_end) in [("Extend start", false), ("Extend end", true)] {
                if ui.button(text).clicked() {
                    self.edit(|s| s.extend_track(nr, at_end));
                }
            }
        });
        ui.weak("With Select, drag the points in the drawing to bend the track.");
        self.delete_button(ui);
    }

    /// Buttons that select tracks.
    pub(crate) fn track_list(&mut self, ui: &mut egui::Ui, nrs: &[u32]) {
        for &nr in nrs {
            if ui.button(format!("Track {nr}")).clicked() {
                self.canvas.select(Some(Selection::Track(nr)));
            }
        }
    }
}
