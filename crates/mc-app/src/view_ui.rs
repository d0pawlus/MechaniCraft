//! View mode: playback controls, plot and animation.

use eframe::egui;
use egui_plot::{Line, Plot, VLine};
use mc_view::{Camera, Channel, Derivative, Document, Formula, Playback};

use crate::app::{Command, Curves, Mode, ViewerApp};
use crate::canvas;
use crate::files::Export;
use crate::table_ui::formula_field;

/// Default height of the plot panel in points.
const PLOT_HEIGHT: f32 = 260.0;
/// Playback speed range (model seconds per second).
const SPEED_RANGE: std::ops::RangeInclusive<f64> = 0.05..=4.0;

/// `(t, value)` pairs, or why there are none.
type Samples = Result<Vec<[f64; 2]>, String>;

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
        let formulas = &self.editor.sketch().formulas;
        plot_picker(ui, doc, formulas, &mut self.channel, &mut self.formula);
        path_picker(ui, doc, &mut self.path_node);
        curve_pickers(ui, doc, self.path_node.is_some(), &mut self.curves);
        ui.separator();
        self.formula_list(ui);
        ui.separator();
        ui.horizontal(|ui| {
            for (kind, text, hint) in [
                (
                    Export::Csv,
                    "Export CSV…",
                    "Table of all plots and formulas",
                ),
                (
                    Export::Dxf,
                    "Export DXF…",
                    "Drawing of this frame with the path",
                ),
            ] {
                if ui.button(text).on_hover_text(hint).clicked() {
                    self.queue(Command::Export(kind), ui.ctx());
                }
            }
        });
    }

    /// Formulas of the project and a field for a new one.
    fn formula_list(&mut self, ui: &mut egui::Ui) {
        ui.label("Formulas");
        let mut remove = None;
        for (i, formula) in self.editor.sketch().formulas.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui.small_button("−").on_hover_text("Remove").clicked() {
                    remove = Some(i);
                }
                ui.label(formula);
            });
        }
        if let Some(i) = remove {
            let removed = self.editor.sketch().formulas[i].clone();
            self.formula.take_if(|f| *f == removed);
            self.edit_formulas(|list| {
                list.remove(i);
            });
        }
        if let Some(new) = formula_field(ui, "new formula", "") {
            let new = new.trim().to_owned();
            if !new.is_empty() && !self.editor.sketch().formulas.contains(&new) {
                self.edit_formulas(|list| list.push(new.clone()));
            }
            self.formula = Some(new).filter(|f| !f.is_empty());
        }
        ui.weak("Type a formula of plot names and press Enter, for example hypot(x2', y2').");
    }

    /// Name and samples of what is plotted.
    fn plotted(&self) -> Option<(String, Samples)> {
        let doc = self.doc.as_ref()?;
        if let Some(text) = &self.formula {
            let formula = Formula::parse(text);
            let samples = formula.and_then(|f| doc.results().formula_samples(&f));
            return Some((text.clone(), samples.map_err(|e| e.to_string())));
        }
        let channel = self.channel?;
        Some((doc.label(channel), Ok(doc.samples(channel))))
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
        egui::CentralPanel::default_margins().show(ui, |ui| self.animation(ui));
    }

    /// The moving mechanism; can be zoomed and moved, a double click shows it
    /// all again.
    fn animation(&mut self, ui: &mut egui::Ui) {
        let sense = egui::Sense::click_and_drag();
        let (response, painter) = ui.allocate_painter(ui.available_size(), sense);
        let (origin, size) = canvas::area(response.rect);
        let bounds = self.doc.as_ref().and_then(Document::bounds);
        let whole = Camera::fit(bounds, size, canvas::MARGIN);
        let mut camera = self.view_camera.unwrap_or(whole);
        self.panning = response.dragged_by(egui::PointerButton::Primary);
        self.move_view(ui, &response, &mut camera);
        if camera != whole {
            self.view_camera = Some(camera);
        }
        if response.double_clicked() {
            self.view_camera = None;
        }
        if let (Some(doc), Some(frame)) = (&self.doc, self.playback.frame()) {
            let vt = camera.transform(origin, size);
            let node = self.path_node;
            canvas::paint_curves(ui, &painter, &vt, doc, frame, node, self.curves);
            canvas::paint(ui, &painter, &vt, doc, frame, node);
        }
    }

    fn plot(&mut self, ui: &mut egui::Ui) {
        let Some((label, samples)) = self.plotted() else {
            ui.label("No channel selected.");
            return;
        };
        let samples = match samples {
            Ok(samples) => samples,
            Err(why) => {
                ui.colored_label(ui.visuals().warn_fg_color, format!("{label}: {why}"));
                return;
            }
        };
        let time = self.playback.time;
        // A new id per analysis and channel starts with fitted bounds.
        let response = Plot::new(("channel_plot", self.generation, &label))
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

fn plot_picker(
    ui: &mut egui::Ui,
    doc: &Document,
    formulas: &[String],
    channel: &mut Option<Channel>,
    formula: &mut Option<String>,
) {
    let selected = match (&formula, &channel) {
        (Some(f), _) => f.clone(),
        (None, Some(c)) => doc.label(*c),
        (None, None) => "—".to_owned(),
    };
    egui::ComboBox::from_label("plot")
        .selected_text(selected)
        .show_ui(ui, |ui| {
            if !formulas.is_empty() {
                ui.weak("Formulas");
            }
            for f in formulas {
                let active = formula.as_ref() == Some(f);
                if ui.selectable_label(active, f).clicked() {
                    *formula = Some(f.clone());
                }
            }
            // Derivatives are chosen below, which keeps the list short. A new
            // quantity is shown with the derivative of the last one.
            let value = |c: Channel| c.with_derivative(Derivative::Value);
            let shown = channel.filter(|_| formula.is_none()).map(value);
            let derivative = channel.and_then(Channel::derivative);
            let mut heading = "";
            for c in doc.channels() {
                if c != value(c) {
                    continue;
                }
                let group = doc.results().group(c);
                if group != heading {
                    ui.weak(group);
                    heading = group;
                }
                if ui
                    .selectable_label(shown == Some(c), doc.label(c))
                    .clicked()
                {
                    *channel = Some(derivative.map_or(c, |d| c.with_derivative(d)));
                    *formula = None;
                }
            }
        });
    if let Some(c) = channel.filter(|_| formula.is_none())
        && let Some(current) = c.derivative()
    {
        ui.horizontal(|ui| {
            for (derivative, name) in
                Derivative::ALL
                    .into_iter()
                    .zip(["position", "velocity", "acceleration"])
            {
                if ui.selectable_label(current == derivative, name).clicked() {
                    *channel = Some(c.with_derivative(derivative));
                }
            }
        });
    }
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

/// Choice of curves, each in the color it is drawn in.
fn curve_pickers(ui: &mut egui::Ui, doc: &Document, has_path: bool, curves: &mut Curves) {
    let [velocity, evolute, fixed, moving] = canvas::curve_colors(ui.visuals());
    let text = |text: &str, color| egui::RichText::new(text).color(color);
    ui.add_enabled_ui(has_path, |ui| {
        ui.checkbox(&mut curves.hodograph, text("Velocity", velocity))
            .on_hover_text("Velocity of the node, and the curve of its tip (hodograph)");
        ui.checkbox(&mut curves.evolute, text("Centres of curvature", evolute))
            .on_hover_text("Evolute of the path");
    });
    let selected = curves
        .centrodes
        .map_or_else(|| "none".to_owned(), |nr| format!("link {nr}"));
    egui::ComboBox::from_label("centrodes")
        .selected_text(selected)
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut curves.centrodes, None, "none");
            for l in &doc.scene.links {
                let nr = l.element_nr;
                ui.selectable_value(&mut curves.centrodes, Some(nr), format!("link {nr}"));
            }
        });
    if curves.centrodes.is_some() {
        ui.horizontal(|ui| {
            ui.label(text("on the ground", fixed));
            ui.label(text("on the link", moving));
        });
    }
}
