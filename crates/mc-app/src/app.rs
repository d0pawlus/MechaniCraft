//! Application state: the open project, its analysis, and the two modes.

use std::path::PathBuf;

use eframe::egui::{self, Key, KeyboardShortcut, Modifiers};
use mc_edit::{Canvas, Editor, Sketch, Status, from_json};
use mc_synth::Design;
use mc_view::{Camera, Channel, Document, Imported, Playback, read_sam};

use crate::files::{self, Export, FileEvent, Inbox, Wanted};
use crate::optimize_ui::Optimization;
use crate::wizard_ui::Wizard;

/// Bundled example, shown at start so the web build has something to play.
const DEMO_NAME: &str = "slider-crank (demo)";
const DEMO: &str = include_str!("../../../fixtures/demo/slider-crank.sam");
const NEW_NAME: &str = "Untitled";
/// Width of the side panel in points.
const PANEL_WIDTH: f32 = 260.0;

const SAVE: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::S);
#[cfg(not(target_arch = "wasm32"))]
const QUIT: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Q);
const OPEN: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::O);
const UNDO: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Z);
const REDO: KeyboardShortcut =
    KeyboardShortcut::new(Modifiers::COMMAND.plus(Modifiers::SHIFT), Key::Z);
const REDO_ALT: KeyboardShortcut = KeyboardShortcut::new(Modifiers::COMMAND, Key::Y);

/// What the main area shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Mode {
    /// Animation and plots.
    View,
    /// Drawing and properties.
    Edit,
    /// Searching for better dimensions.
    Optimize,
}

/// What a header button or shortcut asks for. Commands run at the start of the
/// next frame: a field being typed in takes its value only when it loses the
/// focus, which can be later in the frame of the click.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Command {
    New,
    Open,
    Demo,
    Save {
        choose_name: bool,
    },
    Show(Mode),
    /// Start or stop the optimization.
    Optimize(bool),
    /// Take over the best design found.
    UseDesign,
    /// Open the window with the wizards.
    Wizard,
    /// Start a project with the linkage from the wizard.
    CreateDesign,
    /// Write results to a file.
    Export(Export),
    /// Choose a file for something inside the project.
    Load(Wanted),
    #[cfg(not(target_arch = "wasm32"))]
    Quit,
}

/// Something that replaces the open project and so may lose changes.
#[derive(Debug, Clone, PartialEq)]
enum Action {
    New,
    Demo,
    Open {
        name: String,
        bytes: Vec<u8>,
        path: Option<PathBuf>,
    },
    Design {
        name: &'static str,
        design: Box<Design>,
    },
    Close,
}

/// Curves shown in the View mode besides the path.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) struct Curves {
    /// Velocity of the node whose path is shown.
    pub hodograph: bool,
    /// Centres of curvature of that path.
    pub evolute: bool,
    /// Link whose instant centre of rotation is followed.
    pub centrodes: Option<u32>,
}

/// The MechaniCraft application.
pub struct ViewerApp {
    // Project.
    pub(crate) name: String,
    /// Native file that Save writes to.
    path: Option<PathBuf>,
    pub(crate) editor: Editor,
    /// Why the loads of the opened SAM file are missing from the project.
    pub(crate) loads_skipped: Option<String>,

    // Edit mode.
    pub(crate) canvas: Canvas,
    pub(crate) camera: Option<Camera>,
    pub(crate) snap_to_grid: bool,
    /// Where the drawing was shown last, for aiming the pointer in tests.
    #[cfg(test)]
    pub(crate) drawing_rect: Option<egui::Rect>,
    /// The current drag moves the view.
    pub(crate) panning: bool,
    /// Status and the revision it belongs to.
    status: Option<(u64, Status)>,

    // View mode.
    pub(crate) doc: Option<Document>,
    /// Revision of the sketch that `doc` was computed from.
    doc_revision: Option<u64>,
    pub(crate) playback: Playback,
    pub(crate) channel: Option<Channel>,
    /// Plotted instead of `channel`.
    pub(crate) formula: Option<String>,
    pub(crate) path_node: Option<u32>,
    pub(crate) curves: Curves,
    /// View moved by the user; `None` shows the whole motion.
    pub(crate) view_camera: Option<Camera>,
    /// Bumped on every analysis, so the plot forgets its zoom.
    pub(crate) generation: u64,

    pub(crate) optimization: Optimization,
    pub(crate) wizard: Wizard,

    pub(crate) mode: Mode,
    pub(crate) error: Option<String>,
    /// What the user should know about the last file.
    pub(crate) notice: Option<String>,
    inbox: Inbox,
    /// Runs at the start of the next frame.
    command: Option<Command>,
    /// Waits for the user to confirm losing unsaved changes.
    pending: Option<Action>,
    close_confirmed: bool,
    #[cfg(target_arch = "wasm32")]
    unload_guarded: bool,
}

impl Default for ViewerApp {
    fn default() -> Self {
        Self::new()
    }
}

impl ViewerApp {
    /// App with the bundled demo loaded and playing.
    pub fn new() -> Self {
        let mut app = Self {
            name: NEW_NAME.to_owned(),
            path: None,
            editor: Editor::default(),
            loads_skipped: None,
            canvas: Canvas::default(),
            camera: None,
            snap_to_grid: true,
            #[cfg(test)]
            drawing_rect: None,
            panning: false,
            status: None,
            doc: None,
            doc_revision: None,
            playback: Playback::new(Vec::new()),
            channel: None,
            formula: None,
            path_node: None,
            curves: Curves::default(),
            view_camera: None,
            generation: 0,
            optimization: Optimization::default(),
            wizard: Wizard::default(),
            mode: Mode::Edit,
            error: None,
            notice: None,
            inbox: Inbox::default(),
            command: None,
            pending: None,
            close_confirmed: false,
            #[cfg(target_arch = "wasm32")]
            unload_guarded: false,
        };
        app.open(DEMO_NAME, DEMO.as_bytes(), None);
        app
    }

    /// Opens a `.mcraft` or `.SAM` project, or the lines of a DXF drawing. A project that can be animated
    /// starts playing, an unfinished one opens for editing. On error the
    /// current project stays and the message is shown.
    pub fn open(&mut self, name: &str, bytes: &[u8], path: Option<PathBuf>) {
        match read_project(bytes) {
            Ok(opened) => {
                self.replace(name, opened.editor);
                self.loads_skipped = opened.loads_skipped;
                self.notice = opened.notice;
                self.path = path.filter(|p| files::is_native(p));
                self.set_mode(Mode::View);
                if self.doc.is_none() {
                    self.set_mode(Mode::Edit);
                }
            }
            Err(err) => self.error = Some(format!("{name}: {err}")),
        }
    }

    /// Starts over with `editor` and forgets everything about the old project.
    fn replace(&mut self, name: &str, editor: Editor) {
        self.name = name.to_owned();
        self.path = None;
        self.editor = editor;
        self.loads_skipped = None;
        self.canvas = Canvas::default();
        self.camera = None;
        self.status = None;
        self.doc = None;
        self.doc_revision = None;
        self.channel = None;
        self.formula = None;
        self.path_node = None;
        self.curves = Curves::default();
        self.view_camera = None;
        self.reset_optimizer();
        self.wizard.open = false;
        self.error = None;
        self.notice = None;
    }

    pub(crate) fn set_mode(&mut self, mode: Mode) {
        self.canvas.cancel();
        self.editor.end_merge();
        self.mode = mode;
        if mode == Mode::View {
            self.analyze();
        }
    }

    /// Recomputes the animation when the sketch has changed.
    fn analyze(&mut self) {
        if self.doc_revision == Some(self.editor.revision()) {
            return;
        }
        self.doc_revision = Some(self.editor.revision());
        // Coordinate ids change with the sketch, labels do not.
        let label = match (&self.doc, self.channel) {
            (Some(doc), Some(channel)) => Some(doc.label(channel)),
            _ => None,
        };
        let had_doc = self.doc.is_some();
        self.doc = self.document();
        let Some(doc) = &self.doc else {
            self.playback = Playback::new(Vec::new());
            self.channel = None;
            return;
        };
        self.channel = label
            .and_then(|l| doc.channel_by_label(&l))
            .or_else(|| doc.default_channel());
        let node_exists = |nr: &u32| doc.scene.nodes.iter().any(|n| n.nr == *nr);
        self.path_node = match self.path_node.filter(node_exists) {
            None if !had_doc => doc.default_path_node(),
            kept => kept,
        };
        let link_exists = |nr: &u32| doc.scene.links.iter().any(|l| l.element_nr == *nr);
        self.curves.centrodes = self.curves.centrodes.filter(link_exists);
        let (speed, looping) = (self.playback.speed, self.playback.looping);
        self.playback = Playback::new(doc.times());
        (self.playback.speed, self.playback.looping) = (speed, looping);
        self.playback.playing = true;
        self.generation += 1;
    }

    /// Analysed sketch; `None` when not even the first position is solvable.
    fn document(&self) -> Option<Document> {
        let project = self.editor.sketch().compile().ok()?;
        // Loads added in the editor are computed even if others were skipped,
        // but the result must not pass for the forces of the whole file.
        let partial = !project.loads.is_empty();
        let imported = Imported {
            project,
            loads_skipped: self.loads_skipped.clone().filter(|_| !partial),
        };
        let mut doc = Document::analyze(&self.name, imported).ok()?;
        if let Some(why) = self.loads_skipped.as_ref().filter(|_| partial) {
            doc.warnings.push(format!(
                "loads of the .SAM file not imported, forces cover only the loads added here: {why}"
            ));
        }
        (doc.frame_count() > 0).then_some(doc)
    }

    /// Changes the plotted formulas, which do not need a new analysis.
    pub(crate) fn edit_formulas(&mut self, f: impl FnOnce(&mut Vec<String>)) {
        let current = self.doc_revision == Some(self.editor.revision());
        self.edit(|s| {
            f(&mut s.formulas);
            Ok(())
        });
        if current {
            self.doc_revision = Some(self.editor.revision());
        }
    }

    /// Status of the sketch; not refreshed while a node is being dragged.
    pub(crate) fn status(&mut self) -> &Status {
        let revision = self.editor.revision();
        let stale = self.status.as_ref().is_none_or(|(r, _)| *r != revision);
        if self.status.is_none() || (stale && !self.canvas.is_busy()) {
            self.status = Some((revision, self.editor.sketch().status()));
        }
        // Set just above when it was missing.
        self.status.as_ref().map_or(&Status::Empty, |(_, s)| s)
    }

    // --- replacing the project ------------------------------------------------

    /// Runs `action`, after asking when it would lose changes.
    fn request(&mut self, action: Action, ctx: &egui::Context) {
        if self.editor.is_dirty() {
            self.pending = Some(action);
        } else {
            self.run(action, ctx);
        }
    }

    fn run(&mut self, action: Action, ctx: &egui::Context) {
        match action {
            Action::New => {
                self.replace(NEW_NAME, Editor::default());
                self.set_mode(Mode::Edit);
                self.canvas.tool = mc_edit::Tool::Beam;
            }
            Action::Demo => self.open(DEMO_NAME, DEMO.as_bytes(), None),
            Action::Open { name, bytes, path } => self.open(&name, &bytes, path),
            Action::Design { name, design } => self.start_with(name, *design),
            Action::Close => {
                self.close_confirmed = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    /// New project with a linkage from a wizard. It counts as not saved.
    fn start_with(&mut self, name: &str, design: Design) {
        self.replace(name, Editor::default());
        self.edit(|s| {
            *s = design.sketch;
            Ok(())
        });
        self.set_mode(Mode::View);
        self.path_node = design.traced.or(self.path_node);
    }

    pub(crate) fn queue(&mut self, command: Command, ctx: &egui::Context) {
        self.command = Some(command);
        ctx.request_repaint();
    }

    fn execute(&mut self, command: Command, ctx: &egui::Context) {
        match command {
            Command::New => self.request(Action::New, ctx),
            Command::Demo => self.request(Action::Demo, ctx),
            Command::Open => files::pick_file(&self.inbox, ctx, Wanted::Project),
            Command::Load(what) => files::pick_file(&self.inbox, ctx, what),
            Command::Save { choose_name } => self.save(choose_name, ctx),
            Command::Export(kind) => self.export(kind, ctx),
            Command::Show(mode) => self.set_mode(mode),
            Command::Optimize(start) => self.run_optimizer(start),
            Command::UseDesign => self.use_design(),
            Command::Wizard => self.wizard.open = true,
            Command::CreateDesign => {
                if let Some((name, design)) = self.wizard.design() {
                    let design = Box::new(design);
                    self.request(Action::Design { name, design }, ctx);
                }
            }
            // Comes back as a close request, which asks about unsaved changes.
            #[cfg(not(target_arch = "wasm32"))]
            Command::Quit => ctx.send_viewport_cmd(egui::ViewportCommand::Close),
        }
    }

    fn save(&mut self, choose_name: bool, ctx: &egui::Context) {
        self.canvas.cancel();
        let target = self.path.as_deref().filter(|_| !choose_name);
        files::save(&self.inbox, ctx, target, &self.name, self.editor.sketch());
    }

    fn export(&mut self, kind: Export, ctx: &egui::Context) {
        let Some(doc) = &self.doc else {
            return;
        };
        let text = match kind {
            Export::Csv => doc.csv(&self.editor.sketch().formulas),
            Export::Dxf => doc.dxf(self.playback.frame().unwrap_or(0), self.path_node),
        };
        files::export(&self.inbox, ctx, &self.name, kind, text);
    }

    // --- frame ----------------------------------------------------------------

    /// Everything that is not drawing: files, shortcuts, the clock.
    pub(crate) fn tick(&mut self, ctx: &egui::Context) {
        // egui may repeat a frame with the same input to settle the layout.
        if ctx.current_pass_index() > 0 {
            return;
        }
        // A file dialog belongs to the project it was opened for, so nothing
        // may replace that project meanwhile.
        let busy = self.inbox.is_waiting();
        let dropped = ctx.input(|i| i.raw.dropped_files.clone());
        if !dropped.is_empty() && !busy {
            files::receive_dropped(&self.inbox, ctx, dropped);
        }
        if self.pending.is_none() && !busy {
            if let Some(command) = self.command.take() {
                self.execute(command, ctx);
            }
            if !self.wizard.open {
                self.shortcuts(ctx);
            }
        }
        self.handle_files(ctx);
        self.close_request(ctx);
        if !ctx.input(|i| i.pointer.any_down()) {
            self.editor.end_merge();
        }
        if self.mode == Mode::View {
            self.playback.advance(f64::from(ctx.input(|i| i.stable_dt)));
            if self.playback.playing {
                ctx.request_repaint();
            }
        }
        if self.mode == Mode::Optimize {
            self.optimize(ctx);
        }
        #[cfg(target_arch = "wasm32")]
        if self.unload_guarded != self.editor.is_dirty() {
            self.unload_guarded = self.editor.is_dirty();
            crate::web::guard_unload(self.unload_guarded);
        }
    }

    fn handle_files(&mut self, ctx: &egui::Context) {
        for event in self.inbox.take() {
            match event {
                FileEvent::Opened { name, bytes, path } => {
                    self.request(Action::Open { name, bytes, path }, ctx);
                }
                FileEvent::Saved { name, path, sketch } => {
                    self.name = name;
                    self.path = path;
                    self.editor.mark_saved(*sketch);
                    self.error = None;
                }
                FileEvent::Loaded { what, name, bytes } => self.load_part(what, &name, &bytes),
                FileEvent::Exported(name) => {
                    self.error = None;
                    self.notice = Some(format!("Saved {name}."));
                }
                FileEvent::Failed(err) => self.error = Some(err),
            }
        }
    }

    /// Uses a file inside the open project.
    fn load_part(&mut self, what: Wanted, name: &str, bytes: &[u8]) {
        let text = String::from_utf8_lossy(bytes);
        let result = match what {
            Wanted::Motion { element, part } => {
                self.editor.apply(|s| s.load_motion(element, part, &text))
            }
            // Arrives as `FileEvent::Opened`.
            Wanted::Project => Ok(()),
        };
        self.error = result.err().map(|e| format!("{name}: {e}"));
    }

    /// Asks before the window closes with unsaved changes. A browser never
    /// sends the request.
    fn close_request(&mut self, ctx: &egui::Context) {
        // A value that is still being typed counts as a change once the field
        // loses the focus.
        let typing = self.pending.is_none() && ctx.egui_wants_keyboard_input();
        #[cfg(target_os = "macos")]
        crate::macos::set_unsaved(typing || self.editor.is_dirty());
        if self.close_confirmed || !ctx.input(|i| i.viewport().close_requested()) {
            return;
        }
        if typing {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            drop_focus(ctx);
            #[cfg(not(target_arch = "wasm32"))]
            self.queue(Command::Quit, ctx);
        } else if self.editor.is_dirty() {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.pending = Some(Action::Close);
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context) {
        let pressed = |s: &KeyboardShortcut| ctx.input_mut(|i| i.consume_shortcut(s));
        if pressed(&SAVE) {
            drop_focus(ctx);
            self.queue(Command::Save { choose_name: false }, ctx);
        }
        #[cfg(not(target_arch = "wasm32"))]
        if pressed(&QUIT) {
            drop_focus(ctx);
            self.queue(Command::Quit, ctx);
        }
        if pressed(&OPEN) {
            files::pick_file(&self.inbox, ctx, Wanted::Project);
        }
        // Text fields have their own undo and delete.
        if self.mode == Mode::View || ctx.egui_wants_keyboard_input() {
            return;
        }
        // Redo first: a shortcut also matches with an extra Shift.
        if pressed(&REDO) || pressed(&REDO_ALT) {
            self.redo();
        } else if pressed(&UNDO) {
            self.undo();
        }
        if self.mode != Mode::Edit {
            return;
        }
        let key = |k| ctx.input_mut(|i| i.consume_key(Modifiers::NONE, k));
        if key(Key::Delete) || key(Key::Backspace) {
            self.delete_selected();
        }
        if key(Key::Escape) {
            if !self.canvas.is_busy() {
                self.canvas.tool = mc_edit::Tool::Select;
                self.canvas.select(None);
            }
            self.canvas.cancel();
        }
    }

    pub(crate) fn undo(&mut self) {
        self.canvas.cancel();
        self.editor.undo();
    }

    pub(crate) fn redo(&mut self) {
        self.canvas.cancel();
        self.editor.redo();
    }

    pub(crate) fn delete_selected(&mut self) {
        let result = self.canvas.delete_selected(&mut self.editor);
        self.report(result);
    }

    /// Shows the error of a rejected edit, or clears the last one.
    pub(crate) fn report(&mut self, result: Result<(), mc_edit::EditError>) {
        self.error = result.err().map(|e| e.to_string());
    }

    pub(crate) fn show(&mut self, ui: &mut egui::Ui) {
        if self.inbox.is_waiting() {
            ui.disable();
        }
        egui::Panel::left("controls")
            .default_size(PANEL_WIDTH)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    self.header(ui);
                    match self.mode {
                        Mode::View => self.view_controls(ui),
                        Mode::Edit => self.edit_controls(ui),
                        Mode::Optimize => self.optimize_controls(ui),
                    }
                });
            });
        match self.mode {
            Mode::View => self.view_area(ui),
            Mode::Edit => self.edit_area(ui),
            Mode::Optimize => self.optimize_area(ui),
        }
        self.wizard_window(ui.ctx());
        self.confirm_dialog(ui.ctx());
    }

    /// File buttons, project name and mode switch.
    fn header(&mut self, ui: &mut egui::Ui) {
        ui.heading("MechaniCraft");
        ui.horizontal_wrapped(|ui| {
            if ui.button("New").clicked() {
                self.queue(Command::New, ui.ctx());
            }
            if ui.button("Open…").clicked() {
                self.queue(Command::Open, ui.ctx());
            }
            if ui.button("Save").clicked() {
                self.queue(Command::Save { choose_name: false }, ui.ctx());
            }
            if self.path.is_some() && ui.button("Save as…").clicked() {
                self.queue(Command::Save { choose_name: true }, ui.ctx());
            }
            if ui.button("Wizard…").clicked() {
                self.queue(Command::Wizard, ui.ctx());
            }
            if ui.button("Demo").clicked() {
                self.queue(Command::Demo, ui.ctx());
            }
        });
        ui.weak("Open also takes .SAM and .DXF files; you can drop a file here.");
        ui.separator();
        let mark = if self.editor.is_dirty() { " *" } else { "" };
        ui.strong(format!("{}{mark}", self.name));
        ui.horizontal(|ui| {
            for (mode, text) in [
                (Mode::View, "View"),
                (Mode::Edit, "Edit"),
                (Mode::Optimize, "Optimize"),
            ] {
                if ui.selectable_label(self.mode == mode, text).clicked() && self.mode != mode {
                    self.queue(Command::Show(mode), ui.ctx());
                }
            }
        });
        if let Some(err) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, err);
        }
        if let Some(notice) = &self.notice {
            ui.colored_label(ui.visuals().warn_fg_color, notice);
        }
        ui.separator();
    }

    fn confirm_dialog(&mut self, ctx: &egui::Context) {
        if self.pending.is_none() {
            return;
        }
        let mut discard = false;
        let modal = egui::Modal::new(egui::Id::unique("unsaved")).show(ctx, |ui| {
            ui.heading("Discard unsaved changes?");
            ui.label(format!("Changes to {} are not saved.", self.name));
            ui.horizontal(|ui| {
                discard = ui.button("Discard changes").clicked();
                ui.button("Keep editing").clicked()
            })
            .inner
        });
        if discard {
            if let Some(action) = self.pending.take() {
                self.run(action, ctx);
            }
        } else if modal.inner || modal.should_close() {
            self.pending = None;
        }
    }
}

/// A project that was read from a file.
struct Opened {
    editor: Editor,
    /// Why the loads of a SAM file are missing.
    loads_skipped: Option<String>,
    notice: Option<String>,
}

/// Reads a native or SAM project or a drawing.
fn read_project(bytes: &[u8]) -> Result<Opened, String> {
    let first = bytes.iter().find(|b| !b.is_ascii_whitespace());
    let (mut loads_skipped, mut notice) = (None, None);
    let sketch = if first == Some(&b'{') {
        from_json(bytes).map_err(|e| e.to_string())?
    } else if mc_dxf::is_dxf(bytes) {
        let (sketch, skipped) = read_drawing(bytes)?;
        notice = skipped;
        sketch
    } else {
        let imported = read_sam(bytes).map_err(|e| e.to_string())?;
        loads_skipped = imported.loads_skipped;
        Sketch::from_project(&imported.project)
    };
    Ok(Opened {
        editor: Editor::new(sketch).map_err(|e| e.to_string())?,
        loads_skipped,
        notice,
    })
}

/// Beams from the lines of a DXF drawing, and what was left out.
fn read_drawing(bytes: &[u8]) -> Result<(Sketch, Option<String>), String> {
    let found = mc_dxf::read(bytes).map_err(|e| e.to_string())?;
    let kinds = found.skipped.iter().map(|(kind, n)| format!("{n} {kind}"));
    let kinds = kinds.collect::<Vec<_>>().join(", ");
    if found.lines.is_empty() {
        return Err(if kinds.is_empty() {
            "the drawing is empty".to_owned()
        } else {
            format!("the drawing has no straight lines, only {kinds}")
        });
    }
    let lines: Vec<_> = found.lines.iter().map(|l| l.ends).collect();
    let sketch = Sketch::from_lines(&lines).map_err(|e| e.to_string())?;
    let notice = (!kinds.is_empty())
        .then(|| format!("Only straight lines become beams. Left out: {kinds}."));
    Ok((sketch, notice))
}

/// Makes the field being typed in take its value this frame. A click does this
/// by itself, a shortcut does not.
fn drop_focus(ctx: &egui::Context) {
    ctx.memory_mut(|m| {
        if let Some(id) = m.focused() {
            m.surrender_focus(id);
        }
    });
}

impl eframe::App for ViewerApp {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.tick(ctx);
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.show(ui);
    }
}

#[cfg(test)]
mod tests;
