//! View mode: playback controls, plot and animation.

use eframe::egui;
use egui_plot::{Line, Plot, VLine};
use mc_view::{Channel, Document, Playback};

use crate::app::{Mode, ViewerApp};
use crate::canvas;

/// Default height of the plot panel in points.
const PLOT_HEIGHT: f32 = 260.0;
/// Playback speed range (model seconds per second).
const SPEED_RANGE: std::ops::RangeInclusive<f64> = 0.05..=4.0;

impl ViewerApp {
    pub(crate) fn view_controls(&mut self, ui: &mut egui::Ui) {
        let Some(doc) = &self.doc else {
            return;
        };
        if !doc.warnings.is_empty() {
            for w in &doc.warnings {
                ui.colored_label(ui.visuals().warn_fg_color, w);
            }
            ui.separator();
        }
        playback_controls(ui, &mut self.playback);
        ui.separator();
        channel_picker(ui, doc, &mut self.channel);
        path_picker(ui, doc, &mut self.path_node);
    }

    pub(crate) fn view_area(&mut self, ui: &mut egui::Ui) {
        if self.doc.is_none() {
            let status = self.status().to_string();
            egui::CentralPanel::default_margins().show(ui, |ui| {
                ui.vertical_centered(|ui| {
                    ui.add_space(0.4 * ui.available_height());
                    ui.label("The mechanism cannot be animated yet.");
                    ui.label(status);
                    if ui.button("Go to Edit").clicked() {
                        self.set_mode(Mode::Edit);
                    }
                });
            });
            return;
        }
        egui::Panel::bottom("plot")
            .resizable(true)
            .default_size(PLOT_HEIGHT)
            .show(ui, |ui| self.plot(ui));
        egui::CentralPanel::default_margins().show(ui, |ui| {
            if let Some(doc) = &self.doc {
                canvas::paint(ui, doc, &self.playback, self.path_node);
            }
        });
    }

    fn plot(&mut self, ui: &mut egui::Ui) {
        let (Some(doc), Some(channel)) = (&self.doc, self.channel) else {
            ui.label("No channel selected.");
            return;
        };
        let label = doc.label(channel);
        let samples = doc.samples(channel);
        let time = self.playback.time;
        // A new id per analysis and channel starts with fitted bounds.
        let response = Plot::new(("channel_plot", self.generation, channel))
            .x_axis_label("t [s]")
            .y_axis_label(label.clone())
            .show(ui, |plot| {
                plot.line(Line::new(label, samples));
                plot.vline(VLine::new("t", time));
                plot.pointer_coordinate()
            });
        if response.response.clicked()
            && let Some(p) = response.inner
        {
            self.playback.playing = false;
            self.playback.time = p.x;
        }
    }
}

fn playback_controls(ui: &mut egui::Ui, playback: &mut Playback) {
    let Some((start, end)) = playback.range() else {
        return;
    };
    ui.horizontal(|ui| {
        let text = if playback.playing { "Pause" } else { "Play" };
        if ui.button(text).clicked() {
            playback.playing = !playback.playing;
        }
        ui.checkbox(&mut playback.looping, "Loop");
    });
    ui.add(egui::Slider::new(&mut playback.time, start..=end).text("t [s]"));
    ui.add(
        egui::Slider::new(&mut playback.speed, SPEED_RANGE)
            .logarithmic(true)
            .text("speed"),
    );
    if let Some(frame) = playback.frame() {
        ui.label(format!("frame {} / {}", frame + 1, playback.frame_count()));
    }
}

fn channel_picker(ui: &mut egui::Ui, doc: &Document, channel: &mut Option<Channel>) {
    let selected = channel.map_or_else(|| "—".to_owned(), |c| doc.label(c));
    egui::ComboBox::from_label("plot")
        .selected_text(selected)
        .show_ui(ui, |ui| {
            for c in doc.channels() {
                ui.selectable_value(channel, Some(c), doc.label(c));
            }
        });
}

fn path_picker(ui: &mut egui::Ui, doc: &Document, node: &mut Option<u32>) {
    let selected = node.map_or_else(|| "none".to_owned(), |nr| format!("node {nr}"));
    egui::ComboBox::from_label("path")
        .selected_text(selected)
        .show_ui(ui, |ui| {
            ui.selectable_value(node, None, "none");
            for n in &doc.scene.nodes {
                ui.selectable_value(node, Some(n.nr), format!("node {}", n.nr));
            }
        });
}
