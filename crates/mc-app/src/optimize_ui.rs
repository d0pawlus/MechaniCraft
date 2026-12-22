//! Optimize mode: the task, the running search and its best design.

use eframe::egui::{self, Color32, PointerButton, Pos2, Stroke};
use egui_plot::{Line, Plot};
use mc_edit::{Aim, Bound, Goal, Limit, Parameter, Sketch, Study, Variable};
use mc_opt::{Method, Optimizer, Score, node_path};
use web_time::{Duration, Instant};

use crate::app::{Command, ViewerApp};
use crate::edit_ui::{number, paint_sketch, short};
use crate::table_ui::{formula_field, point_row};

/// Time for rating designs in one frame; leaves some for drawing it.
const BUDGET: Duration = Duration::from_millis(12);
/// Every search starts from the same seed, so that results can be repeated.
const SEED: u64 = 1;
const PLOT_HEIGHT: f32 = 160.0;
/// Range offered for a new dimension, as a share of the size of the mechanism.
const DEFAULT_RANGE: f64 = 0.1;
/// Most points taken over from the path of a node.
const PATH_POINTS: usize = 24;

const METHODS: [(Method, &str, &str); 3] = [
    (
        Method::Global,
        "Search everywhere",
        "Random designs, evolution of the best ones, then refinement.",
    ),
    (
        Method::Local,
        "Refine this design",
        "Improves the drawn design step by step.",
    ),
    (
        Method::Random,
        "Random designs",
        "Tries designs spread over all ranges.",
    ),
];

/// State of the Optimize mode.
#[derive(Default)]
pub(crate) struct Optimization {
    method: Method,
    /// Goal that gets a point when the drawing is clicked.
    pointed: Option<usize>,
    run: Option<Run>,
    pub(crate) error: Option<String>,
}

struct Run {
    optimizer: Optimizer,
    running: bool,
    /// Revision of the sketch that is optimized.
    revision: u64,
    preview: Option<Preview>,
}

/// The best design so far.
struct Preview {
    /// Number of improvements it includes.
    improvements: usize,
    sketch: Sketch,
    /// Paths of the nodes that should follow points.
    paths: Vec<Vec<[f64; 2]>>,
}

impl Run {
    fn refresh_preview(&mut self) {
        let improvements = self.optimizer.history().len();
        let shown = self.preview.as_ref().map(|p| p.improvements);
        if shown == Some(improvements) {
            return;
        }
        self.preview = match self.optimizer.design() {
            Some(Ok(sketch)) => Some(Preview {
                improvements,
                paths: goal_paths(&sketch),
                sketch,
            }),
            _ => None,
        };
    }
}

/// Paths of the nodes with a path goal.
fn goal_paths(sketch: &Sketch) -> Vec<Vec<[f64; 2]>> {
    let nodes = sketch.study.goals.iter().filter_map(|g| match g.aim {
        Aim::Path { node, .. } => Some(node),
        _ => None,
    });
    nodes.map(|nr| node_path(sketch, nr)).collect()
}

impl ViewerApp {
    /// Starts, or stops, the search.
    pub(crate) fn run_optimizer(&mut self, start: bool) {
        self.optimization.error = None;
        if !start {
            if let Some(run) = &mut self.optimization.run {
                run.running = false;
            }
            return;
        }
        self.optimization.pointed = None;
        match Optimizer::new(self.editor.sketch(), self.optimization.method, SEED) {
            Ok(optimizer) => {
                self.optimization.run = Some(Run {
                    optimizer,
                    running: true,
                    revision: self.editor.revision(),
                    preview: None,
                });
            }
            Err(err) => {
                self.optimization.run = None;
                self.optimization.error = Some(err.to_string());
            }
        }
    }

    /// Takes over the best design as one step that can be undone.
    pub(crate) fn use_design(&mut self) {
        if let Some(run) = &self.optimization.run {
            let values = run.optimizer.parameters();
            self.edit(|s| s.set_parameters(&values));
        }
    }

    /// Forgets the search and its result.
    pub(crate) fn reset_optimizer(&mut self) {
        let method = self.optimization.method;
        self.optimization = Optimization {
            method,
            ..Optimization::default()
        };
    }

    /// Continues the search for a part of the frame.
    pub(crate) fn optimize(&mut self, ctx: &egui::Context) {
        let revision = self.editor.revision();
        // The result belongs to the sketch it was made from.
        self.optimization.run.take_if(|r| r.revision != revision);
        let Some(run) = &mut self.optimization.run else {
            return;
        };
        if run.running {
            let start = Instant::now();
            while run.running && start.elapsed() < BUDGET {
                run.running = run.optimizer.step();
            }
            ctx.request_repaint();
        }
        run.refresh_preview();
    }

    #[cfg(test)]
    pub(crate) fn optimizer(&self) -> Option<&Optimizer> {
        self.optimization.run.as_ref().map(|r| &r.optimizer)
    }

    // --- side panel -----------------------------------------------------------------

    pub(crate) fn optimize_controls(&mut self, ui: &mut egui::Ui) {
        let running = self.optimization.run.as_ref().is_some_and(|r| r.running);
        self.search_controls(ui, running);
        ui.separator();
        ui.add_enabled_ui(!running, |ui| self.study_panel(ui));
    }

    fn search_controls(&mut self, ui: &mut egui::Ui, running: bool) {
        ui.add_enabled_ui(!running, |ui| {
            let method = &mut self.optimization.method;
            let current = METHODS.iter().find(|m| m.0 == *method);
            egui::ComboBox::from_id_salt("method")
                .selected_text(current.map_or("", |m| m.1))
                .show_ui(ui, |ui| {
                    for (value, name, hint) in METHODS {
                        ui.selectable_value(method, value, name).on_hover_text(hint);
                    }
                });
        });
        let run = self.optimization.run.as_ref();
        let has_result = run.is_some_and(|r| r.optimizer.best().is_some());
        ui.horizontal(|ui| {
            let text = if running { "Stop" } else { "Start" };
            if ui.button(text).clicked() {
                self.queue(Command::Optimize(!running), ui.ctx());
            }
            let take = egui::Button::new("Use this design");
            if ui.add_enabled(has_result && !running, take).clicked() {
                self.queue(Command::UseDesign, ui.ctx());
            }
        });
        if let Some(err) = &self.optimization.error {
            ui.colored_label(ui.visuals().error_fg_color, err);
        }
        let Some(run) = &self.optimization.run else {
            return;
        };
        let [rated, limit] = run.optimizer.progress();
        if run.running {
            ui.add(egui::ProgressBar::new(rated as f32 / limit.max(1) as f32));
        }
        ui.label(format!("{rated} designs tried"));
        if let Some(best) = run.optimizer.best() {
            ui.label(describe(&best));
        }
        let sketch = self.editor.sketch();
        for (of, value) in run.optimizer.parameters() {
            let old = sketch.parameter(of).unwrap_or(value);
            ui.label(format!("{of}: {} m, was {} m", short(value), short(old)));
        }
    }

    fn study_panel(&mut self, ui: &mut egui::Ui) {
        let sketch = self.editor.sketch();
        let mut study = sketch.study.clone();
        ui.strong("May change");
        variables(ui, sketch, &mut study);
        ui.separator();
        ui.strong("As small as possible");
        goals(ui, sketch, &mut study, &mut self.optimization.pointed);
        ui.separator();
        ui.strong("Limits during the whole motion");
        limits(ui, &mut study);
        ui.separator();
        ui.weak(
            "Formulas use the names of the plots, such as x3, y3', A5'' or DRV7, the time t, and functions such as abs, hypot and max.",
        );
        if study != self.editor.sketch().study {
            self.edit_value(("study", 0), |s| s.edit_study(|t| *t = study));
        }
    }

    // --- main area --------------------------------------------------------------------

    pub(crate) fn optimize_area(&mut self, ui: &mut egui::Ui) {
        let run = self.optimization.run.as_ref();
        if run.is_some_and(|r| r.optimizer.history().iter().any(|(_, s)| s.is_valid())) {
            egui::Panel::bottom("progress")
                .resizable(true)
                .default_size(PLOT_HEIGHT)
                .show(ui, |ui| self.progress_plot(ui));
        }
        egui::CentralPanel::no_frame().show(ui, |ui| self.compare(ui));
    }

    /// Best value against the number of designs tried.
    fn progress_plot(&self, ui: &mut egui::Ui) {
        let Some(run) = &self.optimization.run else {
            return;
        };
        let history = run.optimizer.history().iter();
        let valid = history.filter(|(_, s)| s.is_valid());
        let mut points: Vec<[f64; 2]> = valid.map(|(n, s)| [*n as f64, s.value]).collect();
        if let Some(&[_, last]) = points.last() {
            points.push([run.optimizer.progress()[0] as f64, last]);
        }
        Plot::new("progress_plot")
            .x_axis_label("designs tried")
            .y_axis_label("best value")
            .allow_drag(false)
            .allow_scroll(false)
            .allow_zoom(false)
            .show(ui, |plot| {
                plot.line(Line::new("best", points));
            });
    }

    /// The drawn mechanism, the best design and the points of the goals.
    fn compare(&mut self, ui: &mut egui::Ui) {
        let drawing = self.begin_drawing(ui);
        let response = &drawing.response;
        if response.drag_started_by(PointerButton::Primary) {
            self.panning = true;
        } else if !response.dragged() {
            self.panning = false;
        }
        if let Some(goal) = self.optimization.pointed
            && response.clicked()
            && let Some(pos) = response.interact_pointer_pos()
        {
            let point = drawing.snap.to_grid(drawing.to_model(pos));
            self.edit(|s| {
                s.edit_study(|t| {
                    if let Some(Aim::Path { points, .. }) =
                        t.goals.get_mut(goal).map(|g| &mut g.aim)
                    {
                        points.push(point);
                    }
                })
            });
        }

        let visuals = ui.visuals();
        let (strong, weak) = (visuals.strong_text_color(), visuals.weak_text_color());
        let accent = visuals.hyperlink_color;
        let sketch = self.editor.sketch();
        let pos = |p| drawing.to_pos(p);
        let painter = &drawing.painter;
        let preview = self.optimization.run.as_ref();
        let preview = preview.and_then(|r| r.preview.as_ref());
        if let Some(best) = preview {
            paint_sketch(ui, painter, sketch, None, weak.gamma_multiply(0.5), pos);
            for path in &best.paths {
                let line = path.iter().map(|&p| pos(p)).collect();
                painter.line(line, Stroke::new(1.5, accent));
            }
            paint_sketch(ui, painter, &best.sketch, None, strong, pos);
        } else {
            paint_sketch(ui, painter, sketch, None, strong, pos);
        }
        for goal in &sketch.study.goals {
            if let Aim::Path { points, .. } = &goal.aim {
                for &p in points {
                    paint_target(painter, pos(p), accent);
                }
            }
        }
    }
}

/// Small cross.
pub(crate) fn paint_target(painter: &egui::Painter, c: Pos2, color: Color32) {
    for d in [egui::vec2(4.0, 4.0), egui::vec2(4.0, -4.0)] {
        painter.line_segment([c - d, c + d], Stroke::new(1.5, color));
    }
}

fn describe(score: &Score) -> String {
    if score.missing > 1.0 {
        "No design moves so far.".to_owned()
    } else if score.missing > 0.0 {
        let done = 100.0 * (1.0 - score.missing);
        format!("The best design so far completes {done:.0} % of the motion.")
    } else if score.excess > 0.0 {
        let over = 100.0 * score.excess;
        format!(
            "The best design so far breaks the limits by {} %.",
            short(over)
        )
    } else {
        format!("Best value: {}", short(score.value))
    }
}

// --- parts of the task --------------------------------------------------------------

fn variables(ui: &mut egui::Ui, sketch: &Sketch, study: &mut Study) {
    let size = {
        let nodes = || sketch.nodes.iter().map(|n| n.pos());
        let span = |axis: usize| {
            let values = nodes().map(|p| p[axis]);
            values.clone().fold(f64::MIN, f64::max) - values.fold(f64::MAX, f64::min)
        };
        if sketch.nodes.is_empty() {
            1.0
        } else {
            span(0).max(span(1))
        }
    };
    let mut remove = None;
    for (i, v) in study.variables.iter_mut().enumerate() {
        ui.push_id(("variable", i), |ui| {
            ui.horizontal(|ui| {
                ui.label(v.of.to_string());
                if let Some(min) = number(ui, "from", v.min, 0.001, "") {
                    v.min = min;
                }
                if let Some(max) = number(ui, "to", v.max, 0.001, "") {
                    v.max = max;
                }
                if ui.small_button("−").on_hover_text("Remove").clicked() {
                    remove = Some(i);
                }
            });
        });
    }
    if let Some(i) = remove {
        study.variables.remove(i);
    }
    let all = sketch.nodes.iter();
    let all = all.flat_map(|n| [Parameter::NodeX(n.nr), Parameter::NodeY(n.nr)]);
    let free = all.filter(|of| !study.variables.iter().any(|v| v.of == *of));
    let mut chosen = None;
    egui::ComboBox::from_id_salt("add variable")
        .selected_text("Add a dimension")
        .show_ui(ui, |ui| {
            for of in free.collect::<Vec<_>>() {
                if ui.selectable_label(false, of.to_string()).clicked() {
                    chosen = Some(of);
                }
            }
        });
    if let Some(of) = chosen
        && let Some(value) = sketch.parameter(of)
    {
        let range = DEFAULT_RANGE * size;
        study.variables.push(Variable {
            of,
            min: value - range,
            max: value + range,
        });
    }
}

const AIMS: [&str; 4] = [
    "Distance of a path from points",
    "Peak of a formula",
    "RMS of a formula",
    "Highest value of a formula",
];

/// Index in [`AIMS`].
fn kind(aim: &Aim) -> usize {
    match aim {
        Aim::Path { .. } => 0,
        Aim::Peak(_) => 1,
        Aim::Rms(_) => 2,
        Aim::Highest(_) => 3,
    }
}

fn goals(ui: &mut egui::Ui, sketch: &Sketch, study: &mut Study, pointed: &mut Option<usize>) {
    let several = study.goals.len() > 1;
    let mut remove = None;
    for (i, goal) in study.goals.iter_mut().enumerate() {
        ui.push_id(("goal", i), |ui| {
            ui.horizontal(|ui| {
                let old = kind(&goal.aim);
                let mut new = old;
                egui::ComboBox::from_id_salt("aim")
                    .selected_text(AIMS[old])
                    .show_ui(ui, |ui| {
                        for (k, name) in AIMS.iter().enumerate() {
                            ui.selectable_value(&mut new, k, *name);
                        }
                    });
                if new != old {
                    goal.aim = new_aim(new, &goal.aim, sketch);
                    pointed.take_if(|p| *p == i);
                }
                if ui.small_button("−").on_hover_text("Remove").clicked() {
                    remove = Some(i);
                }
            });
            match &mut goal.aim {
                Aim::Peak(f) | Aim::Rms(f) | Aim::Highest(f) => {
                    if let Some(new) = formula_field(ui, "formula", f) {
                        *f = new;
                    }
                }
                Aim::Path { node, points } => {
                    path_goal(ui, sketch, node, points);
                    let mut on = *pointed == Some(i);
                    if ui.toggle_value(&mut on, "Click points").changed() {
                        *pointed = on.then_some(i);
                    }
                }
            }
            if several && let Some(w) = number(ui, "Weight", goal.weight, 0.01, "") {
                goal.weight = w;
            }
        });
    }
    if let Some(i) = remove {
        study.goals.remove(i);
        *pointed = None;
    }
    if ui.button("Add a goal").clicked() {
        study.goals.push(Goal {
            aim: new_aim(0, &Aim::Peak(String::new()), sketch),
            weight: 1.0,
        });
    }
}

/// Aim of another kind that keeps the formula of `old`.
fn new_aim(kind: usize, old: &Aim, sketch: &Sketch) -> Aim {
    let formula = match old {
        Aim::Peak(f) | Aim::Rms(f) | Aim::Highest(f) => f.clone(),
        Aim::Path { .. } => String::new(),
    };
    match kind {
        1 => Aim::Peak(formula),
        2 => Aim::Rms(formula),
        3 => Aim::Highest(formula),
        _ => {
            let mut free = sketch.nodes.iter().filter(|n| !n.fix_x && !n.fix_y);
            let node = free.next_back().or(sketch.nodes.last());
            Aim::Path {
                node: node.map_or(0, |n| n.nr),
                points: Vec::new(),
            }
        }
    }
}

fn path_goal(ui: &mut egui::Ui, sketch: &Sketch, node: &mut u32, points: &mut Vec<[f64; 2]>) {
    egui::ComboBox::from_id_salt("node")
        .selected_text(format!("node {node}"))
        .show_ui(ui, |ui| {
            for n in &sketch.nodes {
                ui.selectable_value(node, n.nr, format!("node {}", n.nr));
            }
        });
    let mut remove = None;
    egui::Grid::new("points").num_columns(3).show(ui, |ui| {
        for (i, p) in points.iter_mut().enumerate() {
            let (new, removed) = point_row(ui, *p, true);
            *p = new.unwrap_or(*p);
            if removed {
                remove = Some(i);
            }
            ui.end_row();
        }
    });
    if let Some(i) = remove {
        points.remove(i);
    }
    ui.horizontal(|ui| {
        let hint = "Points of the path that this node has now";
        if ui.button("Take current path").on_hover_text(hint).clicked() {
            let path = node_path(sketch, *node);
            let every = path.len().div_ceil(PATH_POINTS).max(1);
            *points = path.into_iter().step_by(every).collect();
        }
        if !points.is_empty() && ui.button("Clear").clicked() {
            points.clear();
        }
    });
}

fn limits(ui: &mut egui::Ui, study: &mut Study) {
    let mut remove = None;
    for (i, limit) in study.limits.iter_mut().enumerate() {
        ui.push_id(("limit", i), |ui| {
            if let Some(new) = formula_field(ui, "formula", &limit.formula) {
                limit.formula = new;
            }
            ui.horizontal(|ui| {
                let names = [(Bound::AtMost, "at most"), (Bound::AtLeast, "at least")];
                let current = names.iter().find(|n| n.0 == limit.bound);
                egui::ComboBox::from_id_salt("bound")
                    .selected_text(current.map_or("", |n| n.1))
                    .width(80.0)
                    .show_ui(ui, |ui| {
                        for (bound, name) in names {
                            ui.selectable_value(&mut limit.bound, bound, name);
                        }
                    });
                if let Some(value) = number(ui, "value", limit.value, 0.01, "") {
                    limit.value = value;
                }
                if ui.small_button("−").on_hover_text("Remove").clicked() {
                    remove = Some(i);
                }
            });
        });
    }
    if let Some(i) = remove {
        study.limits.remove(i);
    }
    if ui.button("Add a limit").clicked() {
        study.limits.push(Limit {
            formula: String::new(),
            bound: Bound::AtMost,
            value: 0.0,
        });
    }
}
