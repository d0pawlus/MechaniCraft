use std::path::Path;

use eframe::egui::{Event, Pos2, Rect, Vec2, vec2};
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;
use mc_edit::{Tool, to_json};

use super::*;

type Ui = Harness<'static, ViewerApp>;

const SIZE: Vec2 = vec2(1100.0, 760.0);

fn harness(app: ViewerApp) -> Ui {
    let mut h = Harness::builder().with_size(SIZE).build_ui_state(
        |ui, app: &mut ViewerApp| {
            let ctx = ui.ctx().clone();
            app.tick(&ctx);
            app.show(ui);
        },
        app,
    );
    h.run_steps(3);
    h
}

fn press(h: &mut Ui, label: &str) {
    // The panel can be longer than the window.
    h.get_by_label(label).scroll_to_me();
    h.run_steps(30);
    h.get_by_label(label).click();
    h.run_steps(3);
}

/// Screen position of model point `p` in the drawing area.
fn screen(h: &Ui, p: [f64; 2]) -> Pos2 {
    let camera = h.state().camera.expect("edit mode was shown");
    let rect: Rect = h.state().drawing_rect.expect("edit mode was shown");
    let vt = camera.transform(
        [f64::from(rect.min.x), f64::from(rect.min.y)],
        [f64::from(rect.width()), f64::from(rect.height())],
    );
    let s = vt.to_screen(p);
    Pos2::new(s[0] as f32, s[1] as f32)
}

fn drag(h: &mut Ui, from: [f64; 2], to: [f64; 2]) {
    let (a, b) = (screen(h, from), screen(h, to));
    h.hover_at(a);
    h.run_steps(1);
    h.drag_at(a);
    h.run_steps(1);
    for i in 1..=4 {
        h.hover_at(a + (b - a) * (i as f32 / 4.0));
        h.run_steps(1);
    }
    h.drop_at(b);
    h.run_steps(2);
}

fn click(h: &mut Ui, p: [f64; 2]) {
    let pos = screen(h, p);
    h.hover_at(pos);
    h.run_steps(1);
    h.drag_at(pos);
    h.run_steps(1);
    h.drop_at(pos);
    h.run_steps(2);
}

/// Click with press and release in one frame, as fast clicks and trackpad taps
/// arrive.
fn tap(h: &mut Ui, p: [f64; 2]) {
    let pos = screen(h, p);
    h.hover_at(pos);
    h.drag_at(pos);
    h.drop_at(pos);
    h.run_steps(3);
}

/// Draws a crank-rocker in a new project with the mouse.
fn draw_four_bar(h: &mut Ui) {
    press(h, "New");
    drag(h, [-0.2, -0.1], [-0.2, 0.0]);
    drag(h, [-0.2, 0.0], [0.15, 0.15]);
    drag(h, [0.15, 0.15], [0.2, -0.1]);
    press(h, "Support");
    click(h, [-0.2, -0.1]);
    click(h, [0.2, -0.1]);
    press(h, "Drive");
    click(h, [-0.2, -0.05]);
}

fn doc_name(app: &ViewerApp) -> Option<&str> {
    app.doc.as_ref().map(|d| d.name.as_str())
}

// --- opening -----------------------------------------------------------------

#[test]
fn starts_with_demo_playing_and_defaults_chosen() {
    let app = ViewerApp::new();
    let doc = app.doc.as_ref().expect("demo loaded");
    assert_eq!(doc.name, DEMO_NAME);
    assert_eq!(app.mode, Mode::View);
    assert!(app.playback.playing);
    assert_eq!(app.channel.map(|c| doc.label(c)).as_deref(), Some("x3"));
    assert_eq!(app.path_node, Some(2));
    assert!(app.error.is_none());
    assert!(!app.editor.is_dirty());
}

#[test]
fn failed_open_keeps_project_and_reports_name() {
    let mut app = ViewerApp::new();
    app.open("broken.sam", b"garbage", None);
    assert_eq!(doc_name(&app), Some(DEMO_NAME));
    let err = app.error.clone().unwrap();
    assert!(err.starts_with("broken.sam: import failed"), "{err}");

    app.open("broken.mcraft", b"{", None);
    assert_eq!(app.name, DEMO_NAME);
    let err = app.error.clone().unwrap();
    assert!(err.starts_with("broken.mcraft: not a Mech"), "{err}");

    app.open("again.sam", DEMO.as_bytes(), None);
    assert!(app.error.is_none());
    assert_eq!(doc_name(&app), Some("again.sam"));
}

#[test]
fn only_native_files_are_saved_over() {
    let mut app = ViewerApp::new();
    app.open("a.sam", DEMO.as_bytes(), Some("/tmp/a.sam".into()));
    assert_eq!(app.path, None);
    let native = to_json(app.editor.sketch());
    app.open("a.mcraft", native.as_bytes(), Some("/tmp/a.mcraft".into()));
    assert_eq!(app.path.as_deref(), Some(Path::new("/tmp/a.mcraft")));
    assert_eq!(app.mode, Mode::View);
}

#[test]
fn unfinished_project_opens_for_editing() {
    let start = DEMO.find("INPUT:").unwrap();
    let end = DEMO.find("GRAVITY:").unwrap();
    let text = format!("{}{}", &DEMO[..start], &DEMO[end..]);
    let mut app = ViewerApp::new();
    app.open("no-input.sam", text.as_bytes(), None);
    assert_eq!(app.name, "no-input.sam");
    assert_eq!(app.mode, Mode::Edit);
    assert!(app.doc.is_none() && app.error.is_none());
    assert_eq!(
        *app.status(),
        Status::Loose {
            missing: 1,
            driven: false
        }
    );
}

#[test]
fn skipped_loads_stay_announced_while_editing() {
    let text = DEMO.replace(
        "  X:0.4\n  Y:0\n",
        "  X:0.4\n  Y:0\n  FORCEBLOCK:\n   EDNR:3\n   ISTORQUE:1\n   ARGTYPE:2\n   DISABLED:0\n",
    );
    let mut app = ViewerApp::new();
    app.open("torque.sam", text.as_bytes(), None);
    let mut h = harness(app);
    press(&mut h, "Edit");
    assert!(
        h.query_by_label_contains("will not be saved").is_some(),
        "the warning is visible in edit mode"
    );
}

// --- editing ---------------------------------------------------------------------

#[test]
fn four_bar_is_drawn_with_the_mouse_and_animated() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    let app = h.state_mut();
    assert_eq!(app.editor.sketch().nodes.len(), 4);
    assert_eq!(app.editor.sketch().links.len(), 3);
    assert_eq!(*app.status(), Status::Ready);

    press(&mut h, "View");
    let app = h.state();
    let doc = app.doc.as_ref().expect("animated");
    assert!(doc.warnings.is_empty(), "{:?}", doc.warnings);
    assert_eq!(doc.frame_count(), 121);
    assert!(app.playback.playing);
}

#[test]
fn click_within_one_frame_reaches_the_tool() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Edit");
    press(&mut h, "Support");
    tap(&mut h, [0.4, 0.0]);
    let node = *h.state().editor.sketch().node(3).unwrap();
    assert_eq!(
        (node.fix_x, node.fix_y),
        (true, false),
        "after rolling in x"
    );
}

#[test]
fn saved_project_opens_the_same() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    let app = h.state_mut();
    let sketch = app.editor.sketch().clone();
    assert!(app.editor.is_dirty());
    app.inbox.push(FileEvent::Saved {
        name: "bar.mcraft".into(),
        path: Some("/tmp/bar.mcraft".into()),
        sketch: Box::new(sketch.clone()),
    });
    h.run_steps(2);
    let app = h.state_mut();
    assert!(!app.editor.is_dirty());
    assert_eq!(app.name, "bar.mcraft");
    app.open("bar.mcraft", to_json(&sketch).as_bytes(), None);
    assert_eq!(*app.editor.sketch(), sketch);
    assert!(app.doc.is_some());
}

#[test]
fn mechanism_that_locks_shows_the_part_it_can_do() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "New");
    // The crank is longer than the rocker: no full turn is possible.
    drag(&mut h, [-0.2, -0.1], [-0.2, 0.15]);
    drag(&mut h, [-0.2, 0.15], [0.1, 0.05]);
    drag(&mut h, [0.1, 0.05], [0.1, -0.1]);
    press(&mut h, "Support");
    click(&mut h, [-0.2, -0.1]);
    click(&mut h, [0.1, -0.1]);
    press(&mut h, "Drive");
    click(&mut h, [-0.2, 0.0]);
    assert_eq!(*h.state_mut().status(), Status::Ready);
    press(&mut h, "View");
    let doc = h.state().doc.as_ref().expect("partial animation");
    assert!(doc.frame_count() > 1 && doc.frame_count() < 121);
    assert!(h.query_by_label_contains("kinematics stopped").is_some());
}

#[test]
fn view_choices_survive_an_edit_by_label() {
    let mut app = ViewerApp::new();
    let doc = app.doc.as_ref().unwrap();
    app.channel = doc.channel_by_label("y2'");
    app.path_node = Some(3);
    app.set_mode(Mode::Edit);
    // A new node shifts the coordinate ids of the angles, deleting node 3
    // removes what the path was drawn for.
    app.editor.apply(|s| s.move_node(2, [0.1, 0.1])).unwrap();
    app.set_mode(Mode::View);
    let label = |app: &ViewerApp| {
        let doc = app.doc.as_ref().unwrap();
        app.channel.map(|c| doc.label(c))
    };
    assert_eq!(label(&app).as_deref(), Some("y2'"));
    assert_eq!(app.path_node, Some(3));

    app.editor.apply(|s| s.delete_link(2)).unwrap();
    app.channel = app.doc.as_ref().unwrap().channel_by_label("x3");
    app.set_mode(Mode::View);
    assert_eq!(app.path_node, None, "node 3 is gone");
    let doc = app.doc.as_ref().expect("the crank still turns");
    assert!(app.channel.is_some_and(|c| !doc.samples(c).is_empty()));
}

#[test]
fn keyboard_undoes_redoes_and_deletes() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    let drawn = h.state().editor.sketch().clone();
    h.key_press_modifiers(Modifiers::COMMAND, Key::Z);
    h.run_steps(2);
    assert!(h.state().editor.sketch().inputs.is_empty());
    h.key_press_modifiers(Modifiers::COMMAND | Modifiers::SHIFT, Key::Z);
    h.run_steps(2);
    assert_eq!(*h.state().editor.sketch(), drawn);

    h.state_mut().canvas.tool = Tool::Select;
    click(&mut h, [0.15, 0.15]);
    h.key_press(Key::Delete);
    h.run_steps(2);
    assert_eq!(h.state().editor.sketch().links.len(), 1);
}

#[test]
fn dragging_empty_space_moves_the_view_only() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Edit");
    let before = h.state().camera.unwrap();
    let sketch = h.state().editor.sketch().clone();
    drag(&mut h, [0.2, -0.05], [0.25, -0.05]);
    let after = h.state().camera.unwrap();
    assert!(after.center[0] < before.center[0]);
    assert_eq!(*h.state().editor.sketch(), sketch);
}

#[test]
fn wheel_zooms_about_the_pointer() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Edit");
    let point = [0.4, 0.0];
    let pos = screen(&h, point);
    let before = h.state().camera.unwrap().scale;
    h.hover_at(pos);
    h.event(Event::MouseWheel {
        unit: eframe::egui::MouseWheelUnit::Point,
        delta: vec2(0.0, 100.0),
        phase: eframe::egui::TouchPhase::Move,
        source: eframe::egui::MouseWheelSource::Wheel,
        modifiers: Modifiers::NONE,
    });
    h.run_steps(20);
    assert!(h.state().camera.unwrap().scale > 1.2 * before);
    assert!(screen(&h, point).distance(pos) < 0.5);
}

/// Shows node 2 of the demo, clicks into its "x" field and leaves it.
#[test]
fn visiting_a_field_does_not_change_the_value() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Edit");
    h.state_mut()
        .canvas
        .select(Some(mc_edit::Selection::Node(2)));
    h.run_steps(2);
    let sketch = h.state().editor.sketch().clone();
    let field = h.get_by_label("x").rect().center();
    for _ in 0..2 {
        h.hover_at(field);
        h.drag_at(field);
        h.drop_at(field);
        h.run_steps(3);
    }
    h.key_press(Key::Tab);
    h.run_steps(3);
    assert_eq!(*h.state().editor.sketch(), sketch);
    assert!(!h.state().editor.is_dirty());
}

// --- unsaved changes ----------------------------------------------------------------

#[test]
fn replacing_a_changed_project_asks_first() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    let drawn = h.state().editor.sketch().clone();

    for button in ["New", "Demo"] {
        press(&mut h, button);
        assert!(h.query_by_label("Discard unsaved changes?").is_some());
        press(&mut h, "Keep editing");
        assert_eq!(*h.state().editor.sketch(), drawn);
        assert!(h.query_by_label("Discard unsaved changes?").is_none());
    }

    h.state().inbox.push(FileEvent::Opened {
        name: "other.sam".into(),
        bytes: DEMO.into(),
        path: None,
    });
    h.run_steps(3);
    assert_eq!(*h.state().editor.sketch(), drawn);
    press(&mut h, "Discard changes");
    assert_eq!(h.state().name, "other.sam");
    assert!(!h.state().editor.is_dirty());
}

#[test]
fn failed_save_keeps_the_changes_marked() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    h.state_mut().path = Some("/definitely/missing/x.mcraft".into());
    h.key_press_modifiers(Modifiers::COMMAND, Key::S);
    h.run_steps(3);
    assert!(h.state().editor.is_dirty());
    let err = h.state().error.as_deref().unwrap();
    assert!(err.starts_with("x.mcraft: not saved"), "{err}");
}

// --- regressions found in review ----------------------------------------------------

/// Opens the "x" field of node 2 for typing and enters `text`.
fn type_x(h: &mut Ui, text: &str) {
    press(h, "Edit");
    h.state_mut()
        .canvas
        .select(Some(mc_edit::Selection::Node(2)));
    h.run_steps(2);
    let field = h.get_by_label("x").rect().center();
    h.hover_at(field);
    h.drag_at(field);
    h.drop_at(field);
    h.run_steps(3);
    h.key_press_modifiers(Modifiers::COMMAND, Key::A);
    h.event(Event::Text(text.into()));
    h.run_steps(2);
}

fn node_x(h: &Ui, nr: u32) -> f64 {
    h.state().editor.sketch().node(nr).unwrap().x
}

#[test]
fn shortcuts_work_right_after_a_button() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    press(&mut h, "Beam");
    h.key_press_modifiers(Modifiers::COMMAND, Key::Z);
    h.run_steps(2);
    assert!(h.state().editor.sketch().inputs.is_empty());
}

#[test]
fn typed_value_survives_a_click_on_another_node() {
    let mut h = harness(ViewerApp::new());
    type_x(&mut h, "0.09");
    tap(&mut h, [0.4, 0.0]);
    assert_eq!(node_x(&h, 2), 0.09);
    assert_ne!(node_x(&h, 3), 0.09);
}

#[test]
fn saving_includes_the_value_being_typed() {
    let mut h = harness(ViewerApp::new());
    let file = std::env::temp_dir().join(format!("mcraft-typed-{}.mcraft", std::process::id()));
    h.state_mut().path = Some(file.clone());
    h.run_steps(2);
    type_x(&mut h, "0.09");
    h.key_press_modifiers(Modifiers::COMMAND, Key::S);
    h.run_steps(4);
    let written = std::fs::read(&file).unwrap();
    let _ = std::fs::remove_file(&file);
    assert_eq!(from_json(&written).unwrap().node(2).unwrap().x, 0.09);
}

#[test]
fn skipped_loads_stay_announced_when_other_loads_are_added() {
    let text = DEMO.replace(
        "  X:0.4\n  Y:0\n",
        "  X:0.4\n  Y:0\n  FORCEBLOCK:\n   EDNR:3\n   ISTORQUE:1\n   ARGTYPE:2\n   DISABLED:0\n",
    );
    let mut app = ViewerApp::new();
    app.open("torque.sam", text.as_bytes(), None);
    app.editor.apply(|s| s.set_node_mass(2, 1.0)).unwrap();
    app.set_mode(Mode::View);
    let doc = app.doc.as_ref().unwrap();
    assert!(doc.forces.is_some());
    assert!(
        doc.warnings.iter().any(|w| w.contains("not imported")),
        "{:?}",
        doc.warnings
    );
}

/// Crank and rod in line with a guide across them: the counts match, but the
/// first step cannot be solved.
#[test]
fn dead_position_opens_for_editing_with_a_reason() {
    let mut app = ViewerApp::new();
    app.editor
        .apply(|s| {
            s.move_node(2, [0.1, 0.0])?;
            s.move_node(3, [0.4, 0.0])?;
            s.set_support(3, true, false)
        })
        .unwrap();
    assert_eq!(*app.status(), Status::Singular);
    let text = to_json(app.editor.sketch());
    app.open("dead.mcraft", text.as_bytes(), None);
    assert_eq!(app.mode, Mode::Edit);
    assert!(app.doc.is_none());
}

#[test]
fn mass_on_an_imported_beam_acts_in_its_middle() {
    let mut imported = read_sam(DEMO.as_bytes()).unwrap();
    imported.project.loads = Default::default();
    let sketch = Sketch::from_project(&imported.project);
    assert!(!sketch.links.is_empty());
    assert!(sketch.links.iter().all(|l| l.cog == 0.5));
}

/// Click on a button with press and release in one frame.
fn tap_button(h: &mut Ui, label: &str) {
    let pos = h.get_by_label(label).rect().center();
    h.hover_at(pos);
    h.drag_at(pos);
    h.drop_at(pos);
    h.run_steps(4);
}

#[test]
fn tapping_a_header_button_keeps_the_typed_value() {
    let mut h = harness(ViewerApp::new());
    type_x(&mut h, "0.09");
    tap_button(&mut h, "View");
    assert_eq!(h.state().mode, Mode::View);
    assert_eq!(node_x(&h, 2), 0.09);

    let file = std::env::temp_dir().join(format!("mcraft-tap-{}.mcraft", std::process::id()));
    h.state_mut().path = Some(file.clone());
    h.run_steps(2);
    type_x(&mut h, "0.08");
    tap_button(&mut h, "Save");
    let written = std::fs::read(&file).unwrap();
    let _ = std::fs::remove_file(&file);
    assert_eq!(from_json(&written).unwrap().node(2).unwrap().x, 0.08);
}

#[test]
fn quit_shortcut_commits_the_typed_value_and_asks_to_close() {
    let mut h = harness(ViewerApp::new());
    type_x(&mut h, "0.09");
    // Only the press: a step runs one frame per event and shows the last output.
    h.event(egui::Event::Key {
        key: Key::Q,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: Modifiers::COMMAND,
    });
    let mut asked = false;
    for _ in 0..4 {
        h.step();
        asked |= h
            .output()
            .viewport_output
            .values()
            .any(|v| v.commands.contains(&egui::ViewportCommand::Close));
    }
    assert!(asked);
    assert_eq!(node_x(&h, 2), 0.09);
    assert!(h.state().editor.is_dirty());
}

/// One frame in which the system asks to close the window. Returns whether the
/// application refused.
fn ask_to_close(h: &mut Ui) -> bool {
    let viewports = &mut h.input_mut().viewports;
    let events = &mut viewports.entry(egui::ViewportId::ROOT).or_default().events;
    events.push(egui::ViewportEvent::Close);
    h.step();
    let refused = h
        .output()
        .viewport_output
        .values()
        .any(|v| v.commands.contains(&egui::ViewportCommand::CancelClose));
    let viewports = &mut h.input_mut().viewports;
    viewports
        .entry(egui::ViewportId::ROOT)
        .or_default()
        .events
        .clear();
    refused
}

#[test]
fn closing_the_window_asks_about_changes_only() {
    let mut h = harness(ViewerApp::new());
    assert!(!ask_to_close(&mut h));
    press(&mut h, "New");
    draw_four_bar(&mut h);
    assert!(ask_to_close(&mut h));
    assert!(matches!(h.state().pending, Some(Action::Close)));
}

#[test]
fn closing_the_window_keeps_the_value_being_typed() {
    let mut h = harness(ViewerApp::new());
    type_x(&mut h, "0.09");
    assert!(!h.state().editor.is_dirty());
    assert!(ask_to_close(&mut h));
    h.run_steps(3);
    assert_eq!(node_x(&h, 2), 0.09);
    assert!(h.state().editor.is_dirty());
    assert!(ask_to_close(&mut h));
    assert!(matches!(h.state().pending, Some(Action::Close)));
}

// --- motion laws -------------------------------------------------------------

/// Demo in edit mode with its driven link selected.
fn demo_drive() -> Ui {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Edit");
    let sketch = h.state().editor.sketch().clone();
    let driven = sketch
        .links
        .iter()
        .find(|l| sketch.drive_of(l.nr).is_some())
        .expect("the demo is driven")
        .nr;
    let link = Some(mc_edit::Selection::Link(driven));
    h.state_mut().canvas.select(link);
    h.run_steps(3);
    h
}

fn first_part(h: &Ui) -> mc_edit::Step {
    h.state().editor.sketch().inputs[0].motion[0].clone()
}

#[test]
fn motion_law_is_chosen_from_the_list_and_animated() {
    let mut h = demo_drive();
    h.get_by_label("Law").click();
    h.run_steps(3);
    h.get_by_label("Cycloidal").click();
    h.run_steps(3);
    assert_eq!(first_part(&h).law, mc_edit::Law::Cycloidal);
    press(&mut h, "View");
    let doc = h.state().doc.as_ref().expect("still runs");
    let law = &doc.project.mechanism.inputs[0].law;
    assert!(law.eval(0.0).1.abs() < 1e-12, "starts at rest");
}

#[test]
fn motion_file_arrives_in_the_chosen_part() {
    let mut h = demo_drive();
    let element = h.state().editor.sketch().inputs[0].element;
    let load = |h: &mut Ui, bytes: &[u8]| {
        h.state().inbox.push(FileEvent::Loaded {
            what: Wanted::Motion { element, part: 0 },
            name: "cam.txt".into(),
            bytes: bytes.to_vec(),
        });
        h.run_steps(3);
    };
    load(&mut h, b"0 0 0 0\n2 1 0 0\n");
    assert!(matches!(first_part(&h).law, mc_edit::Law::Table(_)));
    assert_eq!(first_part(&h).duration, 2.0);

    let before = first_part(&h);
    load(&mut h, b"not a motion");
    let err = h.state().error.clone().unwrap();
    assert!(err.starts_with("cam.txt: "), "{err}");
    assert_eq!(first_part(&h), before);
}

#[test]
fn parts_can_be_added_and_removed() {
    let mut h = demo_drive();
    press(&mut h, "Add part");
    let parts = |h: &Ui| h.state().editor.sketch().inputs[0].motion.len();
    assert_eq!(parts(&h), 2);
    h.get_all_by_label("Remove").next().unwrap().click();
    h.run_steps(3);
    assert_eq!(parts(&h), 1);
}

#[test]
fn nothing_replaces_the_project_while_a_file_dialog_is_open() {
    let mut h = harness(ViewerApp::new());
    h.state().inbox.pretend_waiting(true);
    h.run_steps(2);
    press(&mut h, "New");
    assert_eq!(h.state().name, DEMO_NAME);
    h.state().inbox.pretend_waiting(false);
    h.run_steps(2);
    press(&mut h, "New");
    assert_eq!(h.state().name, NEW_NAME);
}

// --- springs and loads -------------------------------------------------------

#[test]
fn drawn_spring_becomes_a_damper_with_plots() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    press(&mut h, "Spring");
    drag(&mut h, [0.15, 0.15], [0.3, 0.2]);
    let nr = h.state().editor.sketch().connectors[0].nr;
    h.get_by_label("Kind").click();
    h.run_steps(3);
    h.get_by_label("Damper").click();
    h.run_steps(3);
    let law = &h.state().editor.sketch().connectors[0].law;
    assert!(
        matches!(law, mc_edit::ConnectorLaw::Damper { .. }),
        "{law:?}"
    );

    press(&mut h, "View");
    let doc = h.state().doc.as_ref().expect("runs");
    let force = doc.channel_by_label(&format!("F{nr}")).expect("plotted");
    let speed = doc.channel_by_label(&format!("E{nr}'")).expect("plotted");
    for (f, v) in doc.samples(force).iter().zip(doc.samples(speed)) {
        assert!((f[1] - 10.0 * v[1]).abs() < 1e-9);
    }
}

#[test]
fn rotary_spring_is_added_from_the_link_and_found_again() {
    let mut h = demo_drive();
    press(&mut h, "Add rotary spring");
    press(&mut h, "To ground");
    let nr = h.state().editor.sketch().connectors[0].nr;
    h.get_by_label(&format!("Rotary spring {nr}"));
    let selection = h.state().canvas.selection(h.state().editor.sketch());
    assert_eq!(selection, Some(mc_edit::Selection::Connector(nr)));
    press(&mut h, "Delete");
    assert!(h.state().editor.sketch().connectors.is_empty());
}

#[test]
fn forces_and_torques_get_rows_and_can_be_removed() {
    let mut h = demo_drive();
    press(&mut h, "Add torque");
    press(&mut h, "Add row");
    assert_eq!(h.state().editor.sketch().torques[0].rows.len(), 2);

    let before = h.state().editor.sketch().forces.len();
    let node = Some(mc_edit::Selection::Node(2));
    h.state_mut().canvas.select(node);
    h.run_steps(3);
    press(&mut h, "Add force");
    assert_eq!(h.state().editor.sketch().forces.len(), before + 1);
    press(&mut h, "Remove");
    assert_eq!(h.state().editor.sketch().forces.len(), before);
}

// --- gears -------------------------------------------------------------------

/// A driven crank with a planet on it, geared to a wheel at the fixed end.
fn draw_planetary(h: &mut Ui) {
    press(h, "New");
    drag(h, [0.0, 0.0], [0.2, 0.0]);
    press(h, "Support");
    click(h, [0.0, 0.0]);
    press(h, "Drive");
    click(h, [0.1, 0.0]);
    press(h, "Gear");
    drag(h, [0.0, 0.0], [0.2, 0.0]);
}

#[test]
fn planetary_gear_is_drawn_and_animated() {
    let mut h = harness(ViewerApp::new());
    draw_planetary(&mut h);
    press(&mut h, "Wheel at node 1");
    press(&mut h, "held still");
    let sketch = h.state().editor.sketch();
    let gear = sketch.gears[0];
    assert_eq!(sketch.shaft(gear.nr, 0), Some(mc_edit::Shaft::Ground));

    press(&mut h, "View");
    let doc = h.state().doc.as_ref().expect("runs");
    let last = doc.gears(doc.frame_count() - 1);
    // Equal gears: the planet makes two turns.
    let [sun, planet] = last[0].wheels[..] else {
        panic!("two wheels");
    };
    assert!(sun.turned.abs() < 1e-12);
    assert!((planet.turned - 2.0 * std::f64::consts::TAU).abs() < 1e-9);
    assert_eq!(last[0].belt, None);
    let bounds = doc.bounds().expect("nodes");
    assert!((bounds.min[0] + 0.3).abs() < 1e-3, "{bounds:?}");
}

#[test]
fn gears_become_a_belt_in_the_panel() {
    let mut h = harness(ViewerApp::new());
    draw_planetary(&mut h);
    let nr = h.state().editor.sketch().gears[0].nr;
    press(&mut h, "One gear inside the other");
    let radii: Vec<f64> = h
        .state()
        .editor
        .sketch()
        .gear_circles(nr)
        .iter()
        .map(|c| c.1)
        .collect();
    assert!((radii[0] - 0.4).abs() < 1e-12 && (radii[1] - 0.2).abs() < 1e-12);
    h.get_by_label("Kind").click();
    h.run_steps(3);
    h.get_by_label("Belt").click();
    h.run_steps(3);
    press(&mut h, "Crossed");
    let gear = h.state().editor.sketch().gears[0];
    assert!(
        matches!(gear.mesh, mc_edit::Mesh::Belt { crossed: true, .. }),
        "{gear:?}"
    );
    // Found again from the node, also when a link covers it.
    h.state_mut()
        .canvas
        .select(Some(mc_edit::Selection::Node(2)));
    h.run_steps(3);
    press(&mut h, &format!("Belt {nr}"));
    press(&mut h, "Delete");
    assert!(h.state().editor.sketch().gears.is_empty());
}

// --- tracks ------------------------------------------------------------------

/// Slider-crank whose rod end is guided by a horizontal track.
fn draw_track(h: &mut Ui) {
    press(h, "New");
    drag(h, [-0.2, 0.0], [-0.2, 0.1]);
    drag(h, [-0.2, 0.1], [0.1, 0.0]);
    press(h, "Support");
    click(h, [-0.2, 0.0]);
    press(h, "Drive");
    click(h, [-0.2, 0.05]);
    press(h, "Track");
    drag(h, [0.1, 0.0], [0.3, 0.0]);
}

#[test]
fn bent_track_guides_the_rod_in_the_animation() {
    let mut h = harness(ViewerApp::new());
    draw_track(&mut h);
    let nr = h.state().editor.sketch().tracks[0].nr;
    press(&mut h, "Select");
    drag(&mut h, [0.3, 0.0], [0.3, 0.1]);
    let points = h.state().editor.sketch().track_points(nr);
    assert!(points[2][1] > 0.05, "{points:?}");
    press(&mut h, "Extend end");
    assert_eq!(h.state().editor.sketch().track_points(nr).len(), 4);

    press(&mut h, "View");
    let doc = h.state().doc.as_ref().expect("runs");
    assert_eq!(doc.warnings, Vec::<String>::new());
    assert_eq!(doc.tracks(0), doc.tracks(60), "fixed to the ground");
    let y = doc.channel_by_label("y3").expect("plotted");
    let highest = doc.samples(y).iter().map(|p| p[1]).fold(0.0, f64::max);
    assert!(highest > 1e-3, "{highest}");
}

// --- optimization ------------------------------------------------------------

/// Four-bar linkage of which the height of one support may change. The rocker
/// end should pass a point that it reaches with the support at -0.15.
fn optimization_task(h: &mut Ui) {
    use mc_edit::{Aim, Goal, Parameter, Variable};
    draw_four_bar(h);
    let app = h.state_mut();
    app.edit(|s| {
        s.edit_study(|t| {
            t.variables = vec![Variable {
                of: Parameter::NodeY(4),
                min: -0.2,
                max: -0.05,
            }];
            t.goals = vec![Goal {
                aim: Aim::Path {
                    node: 3,
                    points: vec![[0.05, 0.1146]],
                },
                weight: 1.0,
            }];
        })
    });
    press(h, "Optimize");
}

#[test]
fn best_design_is_found_and_taken_over_in_one_step() {
    let mut h = harness(ViewerApp::new());
    optimization_task(&mut h);
    let before = h.state().editor.sketch().clone();
    h.state_mut().run_optimizer(true);
    let first = {
        h.run_steps(1);
        h.state().optimizer().unwrap().history()[0].1
    };
    for _ in 0..2000 {
        if h.state().optimizer().unwrap().best().unwrap().value < 0.5 * first.value {
            break;
        }
        h.run_steps(1);
    }
    let best = h.state().optimizer().unwrap().best().unwrap();
    assert!(best.is_valid() && best.value < 0.5 * first.value);
    assert_eq!(*h.state().editor.sketch(), before, "nothing changes yet");

    press(&mut h, "Stop");
    let rated = h.state().optimizer().unwrap().progress()[0];
    h.run_steps(5);
    assert_eq!(h.state().optimizer().unwrap().progress()[0], rated);
    let [(_, y)] = h.state().optimizer().unwrap().parameters()[..] else {
        panic!("one dimension");
    };
    press(&mut h, "Use this design");
    let node = |h: &Ui| h.state().editor.sketch().node(4).unwrap().y;
    assert_eq!(node(&h), y);
    assert!(h.state().optimizer().is_none(), "belongs to the old design");
    h.state_mut().undo();
    assert_eq!(*h.state().editor.sketch(), before);
}

#[test]
fn optimization_says_what_is_missing() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    press(&mut h, "Optimize");
    press(&mut h, "Start");
    let error = h.state().optimization.error.clone().unwrap();
    assert!(error.contains("at least one dimension"), "{error}");
    press(&mut h, "New");
    h.run_steps(2);
    press(&mut h, "Discard changes");
    assert_eq!(h.state().optimization.error, None);
}

#[test]
fn changing_the_mechanism_ends_the_search() {
    let mut h = harness(ViewerApp::new());
    optimization_task(&mut h);
    press(&mut h, "Start");
    assert!(h.state().optimizer().is_some());
    h.state_mut().edit(|s| s.set_node_mass(3, 1.0));
    h.run_steps(2);
    assert!(h.state().optimizer().is_none());
}

#[test]
fn target_points_are_clicked_in_the_drawing() {
    use mc_edit::Aim;
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    press(&mut h, "Optimize");
    press(&mut h, "Add a goal");
    click(&mut h, [0.0, 0.1]);
    press(&mut h, "Click points");
    click(&mut h, [0.0, 0.1]);
    click(&mut h, [0.1, 0.1]);
    let goals = &h.state().editor.sketch().study.goals;
    let [goal] = &goals[..] else {
        panic!("{goals:?}");
    };
    let Aim::Path { node, points } = &goal.aim else {
        panic!("{goal:?}");
    };
    assert_eq!(*node, 3, "the last free node");
    assert_eq!(points.len(), 2, "{points:?}");
    press(&mut h, "Take current path");
    let goal = &h.state().editor.sketch().study.goals[0];
    assert!(matches!(&goal.aim, Aim::Path { points, .. } if (13..=24).contains(&points.len())));
}

#[test]
fn typed_formula_is_plotted_and_saved_without_a_new_analysis() {
    let mut h = harness(ViewerApp::new());
    let generation = h.state().generation;
    let field = |h: &mut Ui, text: &str| {
        let label = "formula";
        h.get_by(|n| n.placeholder() == Some(label)).scroll_to_me();
        h.run_steps(5);
        h.get_by(|n| n.placeholder() == Some(label)).focus();
        h.run_steps(2);
        h.event(Event::Text(text.to_owned()));
        h.run_steps(2);
        h.key_press(eframe::egui::Key::Enter);
        h.run_steps(2);
    };
    field(&mut h, "hypot(x2, y2)");
    assert_eq!(h.state().formula.as_deref(), Some("hypot(x2, y2)"));
    assert_eq!(h.state().editor.sketch().formulas, ["hypot(x2, y2)"]);
    press(&mut h, "Edit");
    press(&mut h, "View");
    assert_eq!(h.state().generation, generation, "not analysed again");
    assert_eq!(h.state().formula.as_deref(), Some("hypot(x2, y2)"));
}

// --- wizards -----------------------------------------------------------------

#[test]
fn wizard_starts_an_unsaved_project_that_shows_the_line() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Wizard…");
    press(&mut h, "Straight line");
    press(&mut h, "Hoecken");
    press(&mut h, "Create project");
    let app = h.state();
    assert_eq!((app.name.as_str(), app.mode), ("Hoecken", Mode::View));
    assert!(!app.wizard.open && app.editor.is_dirty());
    assert_eq!(app.path_node, Some(5));
    assert!(app.doc.is_some() && app.error.is_none());
}

#[test]
fn wizard_asks_before_it_replaces_unsaved_changes() {
    let mut h = harness(ViewerApp::new());
    draw_four_bar(&mut h);
    let drawn = h.state().editor.sketch().clone();
    press(&mut h, "Wizard…");
    press(&mut h, "Create project");
    assert_eq!(*h.state().editor.sketch(), drawn);
    press(&mut h, "Keep editing");
    assert!(h.state().wizard.open, "what was typed is not lost");
    press(&mut h, "Create project");
    press(&mut h, "Discard changes");
    assert_eq!(h.state().name, "Four-bar linkage");
    assert_eq!(h.state().editor.sketch().nodes.len(), 5);
}

#[test]
fn wizard_says_why_there_is_no_linkage() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Wizard…");
    assert!(h.state().wizard.notes().unwrap()[0].contains("Crank-rocker"));
    h.get_by_label("Crank").scroll_to_me();
    h.get_by_role_and_label(eframe::egui::accesskit::Role::SpinButton, "Crank")
        .click();
    h.run_steps(3);
    h.event(Event::Text("5".to_owned()));
    h.run_steps(1);
    h.key_press(eframe::egui::Key::Enter);
    h.run_steps(3);
    let why = h.state().wizard.notes().unwrap_err();
    assert!(why.contains("do not reach"), "{why}");
    assert!(h.state().wizard.design().is_none());
    press(&mut h, "Cancel");
    assert!(!h.state().wizard.open);
    assert_eq!(h.state().name, DEMO_NAME);
}

// --- drawings and exports ----------------------------------------------------

#[test]
fn exported_drawing_opens_as_beams_for_editing() {
    let mut app = ViewerApp::new();
    let text = app.doc.as_ref().unwrap().dxf(0, Some(2));
    app.open("part.dxf", text.as_bytes(), None);
    assert_eq!((app.error.clone(), app.notice.clone()), (None, None));
    assert_eq!((app.name.as_str(), app.mode), ("part.dxf", Mode::Edit));
    let sketch = app.editor.sketch();
    assert_eq!((sketch.links.len(), sketch.nodes.len()), (2, 3), "joined");
}

#[test]
fn drawing_tells_what_was_left_out() {
    let mut app = ViewerApp::new();
    let arc = "0\nARC\n10\n0\n20\n0\n40\n1\n";
    let file = |entities: &str| format!("0\nSECTION\n2\nENTITIES\n{entities}0\nENDSEC\n0\nEOF\n");
    app.open("arcs.dxf", file(arc).as_bytes(), None);
    let err = app.error.clone().unwrap();
    assert!(err.contains("no straight lines, only 1 ARC"), "{err}");
    assert_eq!(app.name, DEMO_NAME, "the project stays");
    let line = "0\nLINE\n10\n0\n20\n0\n11\n9\n21\n0\n";
    app.open("mixed.dxf", file(&format!("{line}{arc}")).as_bytes(), None);
    assert!(app.notice.clone().unwrap().contains("Left out: 1 ARC"));
    assert!(app.error.is_none());
}

// --- curves ------------------------------------------------------------------

#[test]
fn view_can_be_moved_and_reset_and_curves_follow_the_mechanism() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "Velocity");
    press(&mut h, "Centres of curvature");
    assert!(h.state().curves.hodograph && h.state().curves.evolute);
    h.state_mut().curves.centrodes = Some(2);
    h.run_steps(2);

    let at = Pos2::new(700.0, 250.0);
    assert_eq!(h.state().view_camera, None);
    h.hover_at(at);
    h.drag_at(at);
    h.run_steps(1);
    h.hover_at(at + vec2(60.0, 20.0));
    h.run_steps(1);
    h.drop_at(at + vec2(60.0, 20.0));
    h.run_steps(2);
    assert!(h.state().view_camera.is_some());
    // A test frame takes a quarter of a second.
    h.ctx
        .options_mut(|o| o.input_options.max_double_click_delay = 3.0);
    for _ in 0..2 {
        h.drag_at(at);
        h.drop_at(at);
        h.run_steps(1);
    }
    h.run_steps(2);
    assert_eq!(h.state().view_camera, None, "a double click shows it all");

    // The link of the centrodes disappears.
    h.state_mut().edit(|s| s.delete_link(2));
    press(&mut h, "Edit");
    press(&mut h, "View");
    assert_eq!(h.state().curves.centrodes, None);
}

// --- typed dimensions, wheel drives, plot derivatives -------------------------

/// Types into the number field with `label` and leaves it.
fn type_into(h: &mut Ui, label: &str, text: &str) {
    let field = h.get_by_label(label).rect().center();
    h.hover_at(field);
    h.drag_at(field);
    h.drop_at(field);
    h.run_steps(3);
    h.key_press_modifiers(Modifiers::COMMAND, Key::A);
    h.event(Event::Text(text.into()));
    h.run_steps(2);
    h.key_press(Key::Enter);
    h.run_steps(2);
}

#[test]
fn link_length_and_angle_are_typed() {
    let mut h = harness(ViewerApp::new());
    press(&mut h, "New");
    draw_four_bar(&mut h);
    h.state_mut()
        .canvas
        .select(Some(mc_edit::Selection::Link(1)));
    h.run_steps(2);
    type_into(&mut h, "Length", "0.3");
    type_into(&mut h, "Angle", "0");
    let [p, q] = h.state().editor.sketch().link_ends(1).unwrap();
    assert!((q[0] - p[0] - 0.3).abs() < 1e-9 && (q[1] - p[1]).abs() < 1e-9);
    type_into(&mut h, "Length", "0");
    let [_, same] = h.state().editor.sketch().link_ends(1).unwrap();
    assert_eq!(same, q, "a length of zero is ignored");
}

#[test]
fn derivatives_of_the_plotted_quantity_are_chosen_below_it() {
    let mut h = harness(ViewerApp::new());
    let label = |h: &Ui| {
        let app = h.state();
        app.doc.as_ref().unwrap().label(app.channel.unwrap())
    };
    press(&mut h, "velocity");
    assert_eq!(label(&h), "x3'");
    press(&mut h, "acceleration");
    assert_eq!(label(&h), "x3''");
    press(&mut h, "position");
    assert_eq!(label(&h), "x3");
}
