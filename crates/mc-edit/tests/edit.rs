//! Behaviour of the editor model: building, editing, undo and files.

use std::f64::consts::{PI, TAU};

use approx::assert_abs_diff_eq;
use mc_core::analyze;
use mc_edit::{
    Between, Canvas, ConnectorLaw, Coupling, DriveKind, EditError, Editor, End, Force, ForceBy,
    FormatError, Gravity, Law, LinkShape, MAX_PARTS, MAX_STEPS, Mesh, Selection, Shaft, Sketch,
    Snap, Status, Step, Tool, from_json, to_json,
};
use mc_samfile::import_project;

const DEMO: &str = include_str!("../../../fixtures/demo/slider-crank.sam");
const SNAP: Snap = Snap {
    radius: 0.015,
    grid: Some(0.05),
};

/// Four-bar A(0,0) B(0,0.1) C(0.35,0.25) D(0.4,0); links AB, BC, CD.
fn four_bar() -> Sketch {
    let mut s = Sketch::default();
    s.add_link(
        LinkShape::Beam,
        End::Point([0.0, 0.0]),
        End::Point([0.0, 0.1]),
    )
    .unwrap();
    s.add_link(LinkShape::Beam, End::Node(2), End::Point([0.35, 0.25]))
        .unwrap();
    s.add_link(LinkShape::Beam, End::Node(3), End::Point([0.4, 0.0]))
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.set_support(4, true, true).unwrap();
    s
}

fn driven_four_bar() -> Sketch {
    let mut s = four_bar();
    s.add_drive(1).unwrap();
    s
}

fn demo() -> Sketch {
    Sketch::from_project(&import_project(DEMO.as_bytes()).unwrap())
}

/// Every number a sketch refers to exists: `compile` checks elements, this
/// adds what it silently ignores.
fn assert_consistent(s: &Sketch) {
    s.compile().expect("compiles");
    for a in &s.angles {
        let used = s.links.iter().any(|l| l.angles.contains(&a.nr))
            || s.couplings.iter().any(|c| c.angles.contains(&a.nr))
            || s.connectors
                .iter()
                .any(|c| matches!(c.between, Between::Angles(n) if n.contains(&a.nr)));
        let used = used
            || s.gears
                .iter()
                .any(|g| g.wheels().iter().any(|w| w.angle == a.nr));
        assert!(used, "angle {} is left over", a.nr);
    }
}

// --- building and status ---------------------------------------------------

#[test]
fn four_bar_from_scratch_turns_a_full_revolution() {
    let s = driven_four_bar();
    assert_eq!(s.status(), Status::Ready);
    let mech = s.compile().unwrap().mechanism;
    let traj = analyze(&mech).unwrap();
    assert!(traj.failure.is_none(), "{:?}", traj.failure);
    let (x, y) = mech.node(2).unwrap();
    for state in &traj.states {
        let th = PI / 2.0 + TAU * state.t;
        assert_abs_diff_eq!(state.q[x.0], 0.1 * th.cos(), epsilon = 1e-9);
        assert_abs_diff_eq!(state.q[y.0], 0.1 * th.sin(), epsilon = 1e-9);
    }
}

#[test]
fn status_names_what_is_missing() {
    assert_eq!(Sketch::default().status(), Status::Empty);

    let mut s = four_bar();
    assert_eq!(
        s.status(),
        Status::Loose {
            missing: 1,
            driven: false
        }
    );
    s.set_support(4, false, false).unwrap();
    assert_eq!(
        s.status(),
        Status::Loose {
            missing: 3,
            driven: false
        }
    );
    s.add_drive(1).unwrap();
    assert_eq!(
        s.status(),
        Status::Loose {
            missing: 2,
            driven: true
        }
    );
}

#[test]
fn rigid_structure_is_not_told_to_add_a_drive() {
    let mut s = four_bar();
    s.set_welded(1, 2, true).unwrap();
    assert_eq!(s.status(), Status::Rigid);
    assert!(!s.status().to_string().starts_with("Add a drive"));
    s.add_drive(1).unwrap();
    assert_eq!(s.status(), Status::Overconstrained { excess: 1 });
}

#[test]
fn singular_system_with_matching_counts_is_not_ready() {
    // A driven beam between two pins, and two beams hanging loose.
    let mut s = Sketch::default();
    s.add_link(
        LinkShape::Beam,
        End::Point([0.0, 0.0]),
        End::Point([1.0, 0.0]),
    )
    .unwrap();
    s.add_link(LinkShape::Beam, End::Node(1), End::Point([0.0, 1.0]))
        .unwrap();
    s.add_link(LinkShape::Beam, End::Node(3), End::Point([0.0, 2.0]))
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.set_support(2, true, true).unwrap();
    s.add_drive(1).unwrap();
    assert_eq!(s.status(), Status::Singular);
}

#[test]
fn slider_with_fixed_direction_and_length_drive_moves_straight() {
    let mut s = Sketch::default();
    let nr = s
        .add_link(
            LinkShape::Slider,
            End::Point([0.0, 0.0]),
            End::Point([0.3, 0.4]),
        )
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.set_direction_fixed(nr, true).unwrap();
    assert!(s.is_direction_fixed(nr));
    let drive = s.add_drive(nr).unwrap();
    assert_eq!((drive.element, drive.kind), (nr, DriveKind::Length));
    assert_eq!(s.status(), Status::Ready);
    let mech = s.compile().unwrap().mechanism;
    let end = analyze(&mech).unwrap().states.pop().unwrap();
    let (x, y) = mech.node(2).unwrap();
    assert_abs_diff_eq!(end.q[x.0], 0.33, epsilon = 1e-9);
    assert_abs_diff_eq!(end.q[y.0], 0.44, epsilon = 1e-9);
}

// --- drives ------------------------------------------------------------------

#[test]
fn beam_without_ground_cannot_be_driven() {
    let mut s = four_bar();
    assert_eq!(s.add_drive(2), Err(EditError::DriveNeedsGround(2)));
    s.add_drive(1).unwrap();
    assert_eq!(s.add_drive(1), Err(EditError::AlreadyDriven(1)));
}

#[test]
fn second_drive_takes_the_time_grid_of_the_first() {
    let mut s = Sketch::default();
    s.add_link(
        LinkShape::Beam,
        End::Point([0.0, 0.0]),
        End::Point([0.0, 0.1]),
    )
    .unwrap();
    s.add_link(
        LinkShape::Beam,
        End::Point([1.0, 0.0]),
        End::Point([1.0, 0.1]),
    )
    .unwrap();
    s.set_support(1, true, true).unwrap();
    s.set_support(3, true, true).unwrap();
    let first = s.add_drive(1).unwrap();
    s.inputs[0].motion = vec![Step::linear(1.0, 10, 1.0), Step::linear(3.0, 7, -1.0)];
    s.add_drive(2).unwrap();
    assert_eq!(s.status(), Status::Ready);
    let second = &s.inputs[1].motion;
    assert_eq!((second[0].steps, second[1].steps), (10, 7));
    assert_abs_diff_eq!(second[0].travel, TAU / 4.0, epsilon = 1e-12);

    // Timing is shared, travel is not.
    let step = Step::linear(2.0, 20, 0.5);
    s.set_step(first.element, 0, step.clone()).unwrap();
    assert_eq!(s.inputs[0].motion[0], step);
    assert_eq!(s.inputs[1].motion[0].steps, 20);
    assert_abs_diff_eq!(s.inputs[1].motion[0].travel, TAU / 4.0, epsilon = 1e-12);
    assert_eq!(s.status(), Status::Ready);
}

#[test]
fn removing_a_drive_restores_the_sketch() {
    let before = four_bar();
    let mut s = before.clone();
    s.add_drive(1).unwrap();
    s.remove_drive(1).unwrap();
    assert_eq!(s, before);
    assert_eq!(s.remove_drive(1), Err(EditError::NotDriven(1)));
}

// --- editing and deleting ------------------------------------------------------

#[test]
fn moving_a_node_turns_the_angles_of_its_links() {
    let mut s = driven_four_bar();
    s.move_node(2, [0.1, 0.0]).unwrap();
    let a = s.links[0].angles[0];
    let value = s.angles.iter().find(|x| x.nr == a).unwrap().value;
    assert_abs_diff_eq!(value, 0.0, epsilon = 1e-12);
    assert_eq!(s.status(), Status::Ready);
}

#[test]
fn deleting_leaves_no_dangling_references() {
    let mut s = driven_four_bar();
    s.set_node_mass(3, 2.0).unwrap();
    s.edit_link(2, |l| l.mass = 1.0).unwrap();
    s.forces = vec![
        Force {
            node: 3,
            by: ForceBy::Time,
            rows: vec![[0.0, 1.0, 0.0]],
        },
        Force {
            node: 1,
            by: ForceBy::NodeY(3),
            rows: vec![[0.0, 1.0, 0.0]],
        },
        Force {
            node: 2,
            by: ForceBy::Time,
            rows: vec![[0.0, 1.0, 0.0]],
        },
    ];
    s.set_welded(2, 3, true).unwrap();
    assert_consistent(&s);

    let mut by_node = s.clone();
    by_node.delete_node(3).unwrap();
    assert_consistent(&by_node);
    assert_eq!(by_node.links.len(), 1);
    assert_eq!(by_node.forces.len(), 1, "only the force on node 2 stays");
    assert_eq!(by_node.inputs.len(), 1, "the crank keeps its drive");

    let mut by_link = s.clone();
    by_link.delete_link(1).unwrap();
    assert_consistent(&by_link);
    assert!(by_link.inputs.is_empty(), "the drive goes with the crank");
    assert!(by_link.node(1).is_some(), "a pinned node stays");

    for nr in 1..=4 {
        let mut all = s.clone();
        all.delete_node(nr).unwrap();
        assert_consistent(&all);
    }
}

#[test]
fn deleting_the_last_link_removes_its_loose_nodes() {
    let mut s = Sketch::default();
    s.add_link(
        LinkShape::Beam,
        End::Point([0.0, 0.0]),
        End::Point([1.0, 0.0]),
    )
    .unwrap();
    s.delete_link(1).unwrap();
    assert_eq!(s, Sketch::default());
}

#[test]
fn unwelding_splits_an_angle_shared_by_imported_links() {
    let mut s = four_bar();
    // Links 1 and 2 share the angle at node 2, as in some SAM files.
    let shared = s.links[0].angles[1];
    s.links[1].angles[0] = shared;
    assert!(s.is_welded(1, 2));
    s.set_welded(1, 2, false).unwrap();
    assert!(!s.is_welded(1, 2));
    assert_consistent(&s);
    assert_eq!(s.neighbours(1), [(2, 2)]);
}

#[test]
fn welding_needs_a_common_node() {
    let mut s = four_bar();
    assert_eq!(s.set_welded(1, 3, true), Err(EditError::NotAdjacent(1, 3)));
    s.set_welded(1, 2, true).unwrap();
    s.set_welded(2, 1, true).unwrap();
    assert_eq!(s.couplings.len(), 1);
}

// --- import -----------------------------------------------------------------------

#[test]
fn imported_project_compiles_back_unchanged() {
    let project = import_project(DEMO.as_bytes()).unwrap();
    let sketch = Sketch::from_project(&project);
    assert_eq!(sketch.compile().unwrap(), project);
    assert_eq!(sketch.status(), Status::Ready);
    assert_eq!(sketch.drive_of(1).map(|d| d.element), Some(3));
}

// --- history ------------------------------------------------------------------------

#[test]
fn undo_and_redo_walk_through_edits() {
    let mut e = Editor::new(four_bar()).unwrap();
    assert!(!e.is_dirty() && !e.can_undo());
    e.apply(|s| s.add_drive(1)).unwrap();
    let driven = e.sketch().clone();
    assert!(e.is_dirty());
    e.undo();
    assert_eq!(*e.sketch(), four_bar());
    assert!(!e.is_dirty(), "back at the saved state");
    e.redo();
    assert_eq!(*e.sketch(), driven);
    e.undo();
    e.apply(|s| s.set_node_mass(2, 1.0)).unwrap();
    assert!(!e.can_redo(), "a new edit drops the undone ones");
}

#[test]
fn rejected_edit_changes_nothing() {
    let mut e = Editor::new(four_bar()).unwrap();
    let revision = e.revision();
    assert!(e.apply(|s| s.move_node(2, [0.0, 0.0])).is_err());
    assert!(e.apply(|s| s.set_node_mass(2, -1.0)).is_err());
    assert!(e.apply(|s| s.set_node_mass(2, f64::NAN)).is_err());
    assert_eq!(*e.sketch(), four_bar());
    assert_eq!(e.revision(), revision);
    assert!(!e.can_undo());
}

#[test]
fn merged_edits_are_one_step() {
    let mut e = Editor::new(four_bar()).unwrap();
    for x in [0.01, 0.02, 0.03] {
        e.apply_merged(("move", 2), |s| s.move_node(2, [x, 0.1]))
            .unwrap();
    }
    e.end_merge();
    e.apply_merged(("move", 2), |s| s.move_node(2, [0.5, 0.1]))
        .unwrap();
    e.undo();
    assert_abs_diff_eq!(e.sketch().node(2).unwrap().x, 0.03);
    e.undo();
    assert_eq!(*e.sketch(), four_bar());
}

#[test]
fn saving_an_older_state_leaves_later_edits_unsaved() {
    let mut e = Editor::new(four_bar()).unwrap();
    let written = e.sketch().clone();
    e.apply(|s| s.add_drive(1)).unwrap();
    e.mark_saved(written);
    assert!(e.is_dirty());
    e.mark_saved(e.sketch().clone());
    assert!(!e.is_dirty());
}

// --- files ---------------------------------------------------------------------------

#[test]
fn files_read_back_bit_for_bit() {
    let mut full = driven_four_bar();
    full.move_node(3, [1.0 / 3.0, 0.1 + 0.2]).unwrap();
    full.gravity = Some(Gravity {
        value: 9.81,
        angle: -PI / 2.0,
    });
    full.forces.push(Force {
        node: 3,
        by: ForceBy::NodeX(2),
        rows: vec![[0.0, 1.5, 0.1], [0.7, 1e-300, -PI]],
    });
    for sketch in [Sketch::default(), four_bar(), full, demo()] {
        assert_eq!(from_json(to_json(&sketch).as_bytes()).unwrap(), sketch);
    }
}

#[test]
fn bad_files_give_specific_errors() {
    let good = to_json(&driven_four_bar());
    let error = |text: &str| from_json(text.as_bytes()).unwrap_err();

    assert!(matches!(error("SAMASCII"), FormatError::NotAProject(_)));
    assert!(matches!(
        error(r#"{"format":"other","version":1}"#),
        FormatError::NotAProject(_)
    ));
    // A newer file is recognised even though its body is unknown.
    assert!(matches!(
        error(r#"{"format":"mechanicraft","version":99,"scene":[]}"#),
        FormatError::TooNew { found: 99 }
    ));
    assert!(matches!(
        error(&good[..good.len() / 2]),
        FormatError::NotAProject(_)
    ));
    assert!(matches!(
        error(&good.replace("\"links\"", "\"lynks\"")),
        FormatError::Damaged(_)
    ));

    let mut dangling = driven_four_bar();
    dangling.links[1].nodes[1] = 99;
    let mut endless = driven_four_bar();
    endless.inputs[0].motion[0].steps = MAX_STEPS + 1;
    let mut still = driven_four_bar();
    still.inputs[0].motion[0].duration = 0.0;
    let mut empty = driven_four_bar();
    empty.inputs[0].motion.clear();
    let mut lost = driven_four_bar();
    lost.couplings.push(Coupling {
        nr: 50,
        motor: false,
        angles: [1001, 7],
        fixed: true,
    });
    for bad in [dangling, endless, still, empty, lost] {
        assert!(matches!(
            error(&to_json(&bad)),
            FormatError::Inconsistent(_)
        ));
    }
}

// --- canvas ------------------------------------------------------------------------------

fn with_tool(tool: Tool) -> Canvas {
    let mut c = Canvas::default();
    c.tool = tool;
    c
}

fn draw(c: &mut Canvas, e: &mut Editor, from: [f64; 2], to: [f64; 2]) {
    assert!(c.press(e, from, SNAP));
    c.drag(e, to, SNAP);
    c.release(e, to, SNAP).unwrap();
}

#[test]
fn four_bar_is_built_with_the_pointer_alone() {
    let mut e = Editor::default();
    let mut c = with_tool(Tool::Beam);
    // Slightly off: ends snap to the grid and to existing nodes.
    draw(&mut c, &mut e, [0.004, -0.003], [0.01, 0.098]);
    draw(&mut c, &mut e, [-0.008, 0.106], [0.347, 0.252]);
    draw(&mut c, &mut e, [0.356, 0.245], [0.398, 0.004]);
    assert_eq!(e.sketch().nodes.len(), 4);
    c.tool = Tool::Support;
    c.click(&mut e, [0.0, 0.0], SNAP).unwrap();
    c.click(&mut e, [0.4, 0.0], SNAP).unwrap();
    c.tool = Tool::Drive;
    c.click(&mut e, [0.003, 0.05], SNAP).unwrap();
    assert_eq!(*e.sketch(), driven_four_bar());
    assert_eq!(e.sketch().status(), Status::Ready);
    assert_eq!(c.selection(e.sketch()), Some(Selection::Link(1)));
}

#[test]
fn short_strokes_and_empty_clicks_draw_nothing() {
    let mut e = Editor::default();
    let mut c = with_tool(Tool::Beam);
    draw(&mut c, &mut e, [0.0, 0.0], [0.004, 0.004]);
    c.tool = Tool::Support;
    c.click(&mut e, [1.0, 1.0], SNAP).unwrap();
    c.tool = Tool::Drive;
    c.click(&mut e, [1.0, 1.0], SNAP).unwrap();
    assert_eq!(*e.sketch(), Sketch::default());
    assert!(!e.can_undo());
}

#[test]
fn node_on_the_target_grid_point_is_reused() {
    let mut e = Editor::new(four_bar()).unwrap();
    let mut c = with_tool(Tool::Beam);
    // 0.022 from node 4, beyond the hit radius, but the grid leads there.
    draw(&mut c, &mut e, [0.2, -0.2], [0.4, 0.022]);
    assert_eq!(e.sketch().links[3].nodes[1], 4);
}

#[test]
fn dragging_a_node_is_one_step_and_skips_invalid_places() {
    let mut e = Editor::new(four_bar()).unwrap();
    let mut c = Canvas::default();
    assert!(c.press(&e, [0.001, 0.1], SNAP));
    c.drag(&mut e, [0.05, 0.1], SNAP);
    c.drag(&mut e, [0.0, 0.0], SNAP); // onto node 1: length 0
    assert_abs_diff_eq!(e.sketch().node(2).unwrap().x, 0.05);
    c.drag(&mut e, [0.1, 0.1], SNAP);
    c.release(&mut e, [0.1, 0.1], SNAP).unwrap();
    assert_abs_diff_eq!(e.sketch().node(2).unwrap().x, 0.1);
    e.undo();
    assert_eq!(*e.sketch(), four_bar());
    assert!(
        !c.press(&e, [0.2, -0.3], SNAP),
        "empty space moves the view"
    );
}

#[test]
fn support_clicks_cycle_and_delete_clears_the_selection() {
    let mut e = Editor::new(four_bar()).unwrap();
    let mut c = with_tool(Tool::Support);
    let mut seen = Vec::new();
    for _ in 0..4 {
        c.click(&mut e, [0.35, 0.25], SNAP).unwrap();
        let n = e.sketch().node(3).unwrap();
        seen.push((n.fix_x, n.fix_y));
    }
    assert_eq!(
        seen,
        [(true, true), (false, true), (true, false), (false, false)]
    );
    c.delete_selected(&mut e).unwrap();
    assert_eq!(e.sketch().links.len(), 1);
    assert_eq!(c.selection(e.sketch()), None);
    c.delete_selected(&mut e).unwrap();
}

#[test]
fn centre_of_mass_is_checked_on_a_massless_link() {
    let mut editor = Editor::default();
    let nr = editor
        .apply(|s| {
            s.add_link(
                LinkShape::Beam,
                End::Point([0.0, 0.0]),
                End::Point([1.0, 0.0]),
            )
        })
        .unwrap();
    let before = editor.sketch().clone();
    for cog in [f64::INFINITY, f64::NAN, 5.0, -0.1] {
        let result = editor.apply(|s| s.edit_link(nr, |l| l.cog = cog));
        assert!(result.is_err(), "{cog}");
        assert_eq!(*editor.sketch(), before);
    }
}

#[test]
fn step_limit_covers_the_whole_motion() {
    let mut sketch = demo();
    let part = Step {
        steps: MAX_STEPS / 2,
        ..sketch.inputs[0].motion[0].clone()
    };
    let element = sketch.inputs[0].element;
    sketch.inputs[0].motion = vec![part.clone(); 2];
    assert!(sketch.compile().is_ok());
    sketch.inputs[0].motion = vec![part.clone(); 3];
    assert_eq!(sketch.compile(), Err(EditError::BadMotion(element)));

    sketch.inputs[0].motion = vec![Step { steps: 1, ..part }; MAX_PARTS + 1];
    assert_eq!(sketch.compile(), Err(EditError::BadMotion(element)));
}

// --- motion laws -------------------------------------------------------------

/// Four-bar with a second drive on a link of its own.
fn two_drives() -> (Sketch, [u32; 2]) {
    let mut s = driven_four_bar();
    let extra = s
        .add_link(
            LinkShape::Beam,
            End::Point([1.0, 0.0]),
            End::Point([1.0, 0.1]),
        )
        .unwrap();
    let ground = s.link(extra).unwrap().nodes[0];
    s.set_support(ground, true, true).unwrap();
    s.add_drive(extra).unwrap();
    let elements = [s.inputs[0].element, s.inputs[1].element];
    (s, elements)
}

#[test]
fn drives_with_different_laws_run_on_one_grid() {
    let (mut s, [first, second]) = two_drives();
    let step = |law| Step {
        law,
        ..Step::linear(2.0, 50, 1.5)
    };
    s.set_step(first, 0, step(Law::Cycloidal)).unwrap();
    s.set_step(second, 0, step(Law::Trapezoidal { ramp: 0.2 }))
        .unwrap();
    assert_eq!(s.inputs[0].motion[0].law, Law::Cycloidal);
    assert_eq!(s.status(), Status::Ready);
    let mech = s.compile().unwrap().mechanism;
    let traj = analyze(&mech).unwrap();
    assert!(traj.failure.is_none());
    let mid = &traj.states[25];
    for input in &mech.inputs {
        assert_abs_diff_eq!(input.law.eval(mid.t).0, 0.75, epsilon = 1e-12);
    }
}

#[test]
fn a_new_drive_does_not_copy_the_curve_of_another() {
    let mut s = driven_four_bar();
    let element = s.inputs[0].element;
    s.load_motion(element, 0, "0 0\n1 2\n4 0").unwrap();
    let slider = s
        .add_link(
            LinkShape::Slider,
            End::Point([1.0, 0.0]),
            End::Point([1.0, 0.1]),
        )
        .unwrap();
    s.add_drive(slider).unwrap();
    assert_eq!(s.inputs[1].motion[0].law, Law::Linear);
    assert_abs_diff_eq!(s.inputs[1].motion[0].duration, 4.0, epsilon = 0.0);
}

#[test]
fn parts_are_added_and_removed_for_all_drives() {
    let (mut s, [first, _]) = two_drives();
    s.add_part().unwrap();
    s.set_step(first, 1, Step::linear(0.5, 5, -1.0)).unwrap();
    assert_eq!(s.status(), Status::Ready);
    assert_eq!(s.inputs[1].motion[1], Step::linear(0.5, 5, 0.0));

    s.remove_part(0).unwrap();
    assert_eq!(s.inputs[0].motion, [Step::linear(0.5, 5, -1.0)]);
    assert_eq!(s.status(), Status::Ready);
    assert_eq!(s.remove_part(0), Err(EditError::LastPart));

    // The same grid, divided differently.
    s.inputs[1].motion = vec![Step::linear(0.25, 1, 0.0), Step::linear(0.25, 4, 0.0)];
    assert_eq!(s.add_part(), Err(EditError::UnevenParts));
    assert_eq!(s.remove_part(0), Err(EditError::UnevenParts));
}

#[test]
fn motion_file_sets_the_course_and_duration() {
    let (mut s, [first, _]) = two_drives();
    s.load_motion(first, 0, "t u v a\n1 0.5 0 0\n1.5 0.7 1 0\n3 1 0 0\n")
        .unwrap();
    assert_abs_diff_eq!(s.inputs[1].motion[0].duration, 2.0, epsilon = 0.0);
    let mech = s.compile().unwrap().mechanism;
    let (u, v, _) = mech.inputs[0].law.eval(0.5);
    assert_abs_diff_eq!(u, 0.2, epsilon = 1e-12);
    assert_abs_diff_eq!(v, 1.0, epsilon = 1e-12);

    let before = s.clone();
    let err = s.load_motion(first, 0, "0 0\n1 x").unwrap_err();
    assert!(err.to_string().contains("line 2"), "{err}");
    assert_eq!(s, before);
}

#[test]
fn laws_survive_a_file_and_bad_ones_are_rejected() {
    let (mut s, [first, second]) = two_drives();
    let laws = [
        Law::Harmonic,
        Law::Polynomial,
        Law::Trapezoidal { ramp: 0.25 },
        Law::Spline(vec![[0.0, 0.0], [0.3, 1.0], [1.0, 0.5]]),
        Law::Table(vec![[0.0, 0.0, 0.0, 0.0], [1.0, 1.0, 0.0, 0.0]]),
    ];
    for law in laws {
        let step = Step {
            law,
            ..Step::linear(1.0, 10, 1.0)
        };
        s.set_step(first, 0, step.clone()).unwrap();
        s.set_step(second, 0, step).unwrap();
        assert_eq!(from_json(to_json(&s).as_bytes()).unwrap(), s);
        assert_eq!(Sketch::from_project(&s.compile().unwrap()).inputs, s.inputs);
    }
    let bad = Step {
        law: Law::Spline(vec![[0.0, 0.0], [0.0, 1.0]]),
        ..Step::linear(1.0, 10, 1.0)
    };
    s.set_step(first, 0, bad).unwrap();
    assert!(matches!(
        s.compile(),
        Err(EditError::BadCurve { element, .. }) if element == first
    ));
}

/// A file of phase 4, written by hand in the layout of version 1.
#[test]
fn version_1_files_stay_readable() {
    let text = r#"{
      "format": "mechanicraft", "version": 1,
      "project": {
        "nodes": [
          {"nr": 1, "x": 0, "y": 0, "fix_x": true, "fix_y": true, "mass": 0},
          {"nr": 2, "x": 0.1, "y": 0, "fix_x": false, "fix_y": false, "mass": 2}
        ],
        "angles": [
          {"nr": 1001, "value": 0, "fixed": false},
          {"nr": 1002, "value": 0, "fixed": false},
          {"nr": 1003, "value": 0, "fixed": true}
        ],
        "links": [{"nr": 1, "shape": "beam", "nodes": [1, 2],
          "angles": [1001, 1002], "mass": 1, "cog": 0.5, "inertia": 0}],
        "couplings": [{"nr": 2, "motor": true, "angles": [1003, 1001], "fixed": false}],
        "inputs": [{"element": 2, "motion": [{"duration": 1, "steps": 12, "travel": 3.5}]}],
        "gravity": {"value": 9.81, "angle": -1.5},
        "forces": [{"node": 2, "by": {"node_x": 2}, "rows": [[0, 1, 0]]}]
      }
    }"#;
    let s = from_json(text.as_bytes()).unwrap();
    assert_eq!(s.inputs[0].motion, [Step::linear(1.0, 12, 3.5)]);
    assert_eq!(s.status(), Status::Ready);
}

// --- springs, dampers and torques ------------------------------------------

/// Driven four-bar with a spring from node 3 to the ground, a rotary spring
/// between links 1 and 2, one between link 3 and the ground, and a torque.
fn sprung_four_bar() -> (Sketch, [u32; 3]) {
    let mut s = driven_four_bar();
    let spring = s
        .add_connector(End::Node(3), End::Point([0.6, 0.3]))
        .unwrap();
    let joint = s.add_rotary_connector(1, Some(2)).unwrap();
    let ground = s.add_rotary_connector(3, None).unwrap();
    s.add_torque(3).unwrap();
    s.add_force(3).unwrap();
    assert_consistent(&s);
    (s, [spring, joint, ground])
}

#[test]
fn new_springs_are_relaxed_and_do_not_change_the_motion() {
    let (s, [spring, ..]) = sprung_four_bar();
    assert_eq!(s.status(), Status::Ready);
    let end = s.node(5).unwrap();
    assert!(end.fix_x && end.fix_y, "an end in empty space is grounded");
    assert_abs_diff_eq!(
        s.connector_length(spring),
        0.25_f64.hypot(0.05),
        epsilon = 1e-12
    );

    let project = s.compile().unwrap();
    let traj = analyze(&project.mechanism).unwrap();
    let forces = mc_kineto::kinetostatics(&project.mechanism, &project.loads, &traj).unwrap();
    for f in &forces.states[0].connectors {
        assert_abs_diff_eq!(*f, 0.0, epsilon = 1e-9);
    }
    assert!(forces.states[30].connectors.iter().all(|f| f.abs() > 1e-3));
}

#[test]
fn every_law_suits_every_connector_it_is_offered_for() {
    let (s, nrs) = sprung_four_bar();
    for nr in nrs {
        for index in 0..6 {
            let mut s = s.clone();
            let law = s.default_law(nr, index);
            s.edit_connector(nr, |c| c.law = law.clone()).unwrap();
            // A gas spring acts between nodes only.
            let gas = matches!(law, ConnectorLaw::GasSpring { .. });
            assert_eq!(s.compile().is_ok(), !gas || nr == nrs[0], "{law:?}");
            if s.compile().is_ok() {
                assert_eq!(from_json(to_json(&s).as_bytes()).unwrap(), s);
                assert_eq!(Sketch::from_project(&s.compile().unwrap()), s);
            }
        }
    }
}

#[test]
fn deleting_things_takes_their_springs_and_torques_along() {
    let (s, [spring, joint, ground]) = sprung_four_bar();
    let left = |s: &Sketch| s.connectors.iter().map(|c| c.nr).collect::<Vec<_>>();

    let mut a = s.clone();
    a.delete_link(1).unwrap();
    assert_consistent(&a);
    assert_eq!(left(&a), [spring, ground]);

    let mut b = s.clone();
    b.delete_node(3).unwrap();
    assert_consistent(&b);
    assert_eq!(left(&b), [0; 0]);
    assert!(b.torques.is_empty() && b.forces.is_empty());

    let mut c = s.clone();
    for nr in [spring, joint, ground] {
        c.delete_connector(nr).unwrap();
        assert_consistent(&c);
    }
    assert!(c.node(5).is_some(), "the ground point stays");
    assert_eq!(
        c.delete_connector(spring),
        Err(EditError::UnknownConnector(spring))
    );
}

#[test]
fn rotary_springs_need_a_joint_or_a_fixed_end() {
    let mut s = four_bar();
    assert_eq!(
        s.add_rotary_connector(2, None),
        Err(EditError::NoFixedEnd(2))
    );
    assert_eq!(
        s.add_rotary_connector(1, Some(3)),
        Err(EditError::NotAdjacent(1, 3))
    );
}

#[test]
fn spring_is_drawn_selected_and_deleted_with_the_pointer() {
    let mut e = Editor::new(driven_four_bar()).unwrap();
    let mut c = with_tool(Tool::Spring);
    draw(&mut c, &mut e, [0.35, 0.25], [0.6, 0.3]);
    let nr = e.sketch().connectors[0].nr;
    assert_eq!(c.selection(e.sketch()), Some(Selection::Connector(nr)));

    c.select(None);
    c.tool = Tool::Select;
    c.click(&mut e, [0.475, 0.275], SNAP).unwrap();
    assert_eq!(c.selection(e.sketch()), Some(Selection::Connector(nr)));
    c.delete_selected(&mut e).unwrap();
    assert!(e.sketch().connectors.is_empty());
}

#[test]
fn bad_tables_are_rejected_with_their_owner() {
    let (mut s, [spring, ..]) = sprung_four_bar();
    let good = s.clone();
    s.edit_connector(spring, |c| {
        c.law = ConnectorLaw::SpringCurve(vec![[1.0, 0.0], [0.5, 1.0]]);
    })
    .unwrap();
    assert!(matches!(s.compile(), Err(EditError::BadSpringCurve { nr, .. }) if nr == spring));
    let mut s = good;
    s.torques[0].rows.clear();
    assert!(matches!(s.compile(), Err(EditError::BadTorque(_))));
}

// --- gears, belts and racks ------------------------------------------------

/// Rotation of the wheels of gear `nr` over the whole motion, in turns.
fn wheel_turns(s: &Sketch, nr: u32) -> Vec<f64> {
    assert_eq!(s.status(), Status::Ready);
    let mech = s.compile().unwrap().mechanism;
    let traj = analyze(&mech).unwrap();
    assert!(traj.failure.is_none(), "{:?}", traj.failure);
    let last = &traj.states.last().unwrap().q;
    let wheels = s.gear(nr).unwrap().wheels();
    let turn = |angle| {
        let id = mech.angle(angle).unwrap().0;
        (last[id] - mech.coords[id].value0) / TAU
    };
    wheels.iter().map(|w| turn(w.angle)).collect()
}

fn set_teeth(s: &mut Sketch, nr: u32, values: [f64; 2], inside: bool) {
    s.edit_gear(nr, |g| {
        if let Mesh::Gear {
            teeth, internal, ..
        } = &mut g.mesh
        {
            (*teeth, *internal) = (values, inside);
        }
    })
    .unwrap();
}

/// Driven crank from a fixed node 1 to node 2, 0.3 long.
fn crank() -> Sketch {
    let mut s = Sketch::default();
    let nr = s
        .add_link(
            LinkShape::Beam,
            End::Point([0.0, 0.0]),
            End::Point([0.3, 0.0]),
        )
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.add_drive(nr).unwrap();
    s
}

#[test]
fn planetary_gear_is_built_from_a_crank() {
    let mut s = crank();
    let nr = s.add_gear(1, 2).unwrap();
    assert_consistent(&s);
    assert_eq!(s.shaft(nr, 0), Some(Shaft::Free), "not on the carrier");
    assert!(matches!(s.status(), Status::Loose { missing: 1, .. }));
    s.set_shaft(nr, 0, Shaft::Ground).unwrap();
    assert_consistent(&s);
    set_teeth(&mut s, nr, [40.0, 20.0], false);
    let turns = wheel_turns(&s, nr);
    assert_abs_diff_eq!(turns[0], 0.0);
    assert_abs_diff_eq!(turns[1], 3.0, epsilon = 1e-9);
    let circles = s.gear_circles(nr);
    assert_abs_diff_eq!(circles[0].1, 0.2, epsilon = 1e-12);
    assert_abs_diff_eq!(circles[1].1, 0.1, epsilon = 1e-12);

    // A ring around the same planet: held sun, so it turns by 1 + 40/80.
    let ring = s.add_gear(1, 2).unwrap();
    assert_eq!(s.shaft(ring, 1), Some(Shaft::Gear(nr)));
    s.set_shaft(ring, 0, Shaft::Free).unwrap();
    set_teeth(&mut s, ring, [80.0, 20.0], true);
    assert_consistent(&s);
    let turns = wheel_turns(&s, ring);
    assert_abs_diff_eq!(turns[0], 1.5, epsilon = 1e-9);
    assert_abs_diff_eq!(turns[1], 3.0, epsilon = 1e-9);
}

/// Two parallel cranks on fixed centres 0.5 apart, the first one driven.
fn two_cranks() -> Sketch {
    let mut s = crank();
    s.add_link(
        LinkShape::Beam,
        End::Point([0.5, 0.0]),
        End::Point([0.6, 0.0]),
    )
    .unwrap();
    s.set_support(3, true, true).unwrap();
    s
}

#[test]
fn gears_and_belts_join_the_cranks_at_their_centres() {
    let mut s = two_cranks();
    let nr = s.add_gear(1, 3).unwrap();
    assert_eq!(s.shaft(nr, 0), Some(Shaft::Link(1)));
    set_teeth(&mut s, nr, [20.0, 40.0], false);
    assert_abs_diff_eq!(wheel_turns(&s, nr)[1], -0.5, epsilon = 1e-9);

    s.set_belt(nr, true).unwrap();
    assert_abs_diff_eq!(wheel_turns(&s, nr)[1], 0.5, epsilon = 1e-9);
    s.edit_gear(nr, |g| {
        if let Mesh::Belt { crossed, .. } = &mut g.mesh {
            *crossed = true;
        }
    })
    .unwrap();
    assert_abs_diff_eq!(wheel_turns(&s, nr)[1], -0.5, epsilon = 1e-9);
    assert_eq!(from_json(to_json(&s).as_bytes()).unwrap(), s);
    assert_eq!(Sketch::from_project(&s.compile().unwrap()).gears, s.gears);

    s.set_belt(nr, false).unwrap();
    set_teeth(&mut s, nr, [30.0, 30.0], true);
    assert_eq!(s.compile().unwrap_err(), EditError::BadTeeth(nr));
}

/// Driven crank 1 with a wheel on a rack that slides along x below it.
fn rack_drive() -> (Sketch, u32) {
    let mut s = crank();
    let rack = s
        .add_link(
            LinkShape::Beam,
            End::Point([-0.2, -0.1]),
            End::Point([0.4, -0.1]),
        )
        .unwrap();
    for node in [3, 4] {
        s.set_support(node, false, true).unwrap();
    }
    let nr = s.add_rack(1, rack).unwrap();
    (s, nr)
}

#[test]
fn rack_moves_by_the_circumference() {
    let (s, nr) = rack_drive();
    assert_abs_diff_eq!(wheel_turns(&s, nr)[0], 1.0, epsilon = 1e-9);
    let mech = s.compile().unwrap().mechanism;
    let traj = analyze(&mech).unwrap();
    let x = mech.node(3).unwrap().0.0;
    let way = traj.states.last().unwrap().q[x] - traj.states[0].q[x];
    assert_abs_diff_eq!(way, 0.1 * TAU, epsilon = 1e-9);
    assert_eq!(Sketch::from_project(&s.compile().unwrap()).gears, s.gears);
}

#[test]
fn deleting_things_takes_their_gears_along() {
    let (mut s, _) = rack_drive();
    s.delete_link(3).unwrap();
    assert_consistent(&s);
    assert!(s.gears.is_empty());

    let mut s = two_cranks();
    s.add_gear(1, 3).unwrap();
    for delete in [
        |s: &mut Sketch| s.delete_link(1),
        |s: &mut Sketch| s.delete_node(3),
        |s: &mut Sketch| s.delete_gear(4),
    ] {
        let mut s = s.clone();
        delete(&mut s).unwrap();
        assert_consistent(&s);
        assert!(s.gears.is_empty());
    }
}

#[test]
fn gears_are_drawn_selected_and_deleted_with_the_pointer() {
    let (mut s, nr) = rack_drive();
    s.delete_gear(nr).unwrap();
    let mut e = Editor::new(s).unwrap();
    let mut c = with_tool(Tool::Gear);
    draw(&mut c, &mut e, [0.0, 0.0], [0.05, -0.1]);
    assert!(matches!(e.sketch().gears[0].mesh, Mesh::Rack { .. }));
    let nr = e.sketch().gears[0].nr;
    assert_eq!(c.selection(e.sketch()), Some(Selection::Gear(nr)));

    c.select(None);
    c.click(&mut e, [-0.07, 0.07], SNAP).unwrap();
    assert_eq!(c.selection(e.sketch()), Some(Selection::Gear(nr)));
    c.delete_selected(&mut e).unwrap();

    // Nothing to roll on.
    c.press(&e, [0.0, 0.0], SNAP);
    let result = c.release(&mut e, [0.0, 0.5], SNAP);
    assert_eq!(result, Err(EditError::GearNeedsTarget));
    assert!(!c.press(&e, [0.0, 0.5], SNAP), "moves the view");
}

// --- tracks ------------------------------------------------------------------

/// Driven crank 1-2 of length 0.1 and a rod to node 3, which a straight track
/// along x guides.
fn tracked() -> (Sketch, u32) {
    let mut s = Sketch::default();
    let crank = s
        .add_link(
            LinkShape::Beam,
            End::Point([0.0, 0.0]),
            End::Point([0.1, 0.0]),
        )
        .unwrap();
    s.add_link(LinkShape::Beam, End::Node(2), End::Point([0.4, 0.0]))
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.add_drive(crank).unwrap();
    let nr = s.add_track(3, [0.7, 0.0]).unwrap();
    (s, nr)
}

#[test]
fn track_guides_a_node_and_can_be_bent() {
    let (mut s, nr) = tracked();
    assert_consistent(&s);
    assert_eq!(s.status(), Status::Ready);
    let start = s.track_points(nr)[0];
    assert_abs_diff_eq!(start[0], 0.1, epsilon = 1e-12);
    s.move_track_point(nr, 0, [0.1, 0.1]).unwrap();
    s.move_track_point(nr, 1, [0.4, 0.02]).unwrap();
    assert_eq!(s.node(3).unwrap().pos(), [0.4, 0.02], "the node is a point");
    s.extend_track(nr, true).unwrap();
    s.extend_track(nr, false).unwrap();
    assert_eq!(s.track_points(nr).len(), 5);
    s.remove_track_point(nr, 4).unwrap();
    s.remove_track_point(nr, 0).unwrap();
    s.remove_track_point(nr, 1).unwrap();
    assert_eq!(s.track_points(nr).len(), 3, "the node stays");
    assert_eq!(s.status(), Status::Ready);
    let traj = analyze(&s.compile().unwrap().mechanism).unwrap();
    assert!(traj.failure.is_none(), "{:?}", traj.failure);

    assert_eq!(from_json(to_json(&s).as_bytes()).unwrap(), s);
    let again = Sketch::from_project(&s.compile().unwrap());
    assert_eq!(again.tracks, s.tracks);
}

#[test]
fn track_on_a_link_moves_with_it_and_goes_with_it() {
    let mut s = Sketch::default();
    let mut beam = |from, to| {
        s.add_link(LinkShape::Beam, End::Point(from), End::Point(to))
            .unwrap()
    };
    let arm = beam([0.0, 0.0], [0.6, 0.0]);
    let radius = beam([0.3, 0.0], [0.4, 0.0]);
    s.set_support(1, true, true).unwrap();
    s.set_support(3, true, true).unwrap();
    s.add_drive(arm).unwrap();
    let nr = s.add_track(4, [0.6, 0.0]).unwrap();
    s.edit_track(nr, |t| t.body = Some(arm)).unwrap();
    assert_consistent(&s);
    assert_eq!(s.status(), Status::Ready);
    assert_eq!(s.tracks_on_link(arm), [nr]);
    let project = s.compile().unwrap();
    assert_eq!(Sketch::from_project(&project).tracks, s.tracks);
    for nr in [arm, radius] {
        let mut s = s.clone();
        s.delete_link(nr).unwrap();
        assert_consistent(&s);
        assert!(s.tracks.is_empty());
    }
}

#[test]
fn tracks_are_drawn_bent_and_deleted_with_the_pointer() {
    let (mut s, nr) = tracked();
    s.delete_track(nr).unwrap();
    let mut e = Editor::new(s).unwrap();
    let mut c = with_tool(Tool::Track);
    draw(&mut c, &mut e, [0.4, 0.0], [0.7, 0.0]);
    let nr = e.sketch().tracks[0].nr;
    assert_eq!(c.selection(e.sketch()), Some(Selection::Track(nr)));

    c.tool = Tool::Select;
    draw(&mut c, &mut e, [0.7, 0.0], [0.7, 0.2]);
    let end = *e.sketch().track_points(nr).last().unwrap();
    assert_abs_diff_eq!(end[1], 0.2, epsilon = 1e-9);
    assert_eq!(c.selection(e.sketch()), Some(Selection::Track(nr)));
    e.undo();
    assert_eq!(e.sketch().track_points(nr).last().unwrap()[1], 0.0);

    c.select(None);
    c.click(&mut e, [0.55, 0.0], SNAP).unwrap();
    assert_eq!(c.selection(e.sketch()), Some(Selection::Track(nr)));
    c.delete_selected(&mut e).unwrap();
    assert!(e.sketch().tracks.is_empty());
}

// --- optimization task -------------------------------------------------------

#[test]
fn study_is_saved_and_forgets_deleted_nodes() {
    use mc_edit::{Aim, Goal, Parameter, Variable};
    let mut s = driven_four_bar();
    assert!(!to_json(&s).contains("study"), "left out when empty");
    let variable = |of| Variable {
        of,
        min: 0.1,
        max: 0.2,
    };
    let path = |node| Goal {
        aim: Aim::Path {
            node,
            points: vec![[0.1, 0.2]],
        },
        weight: 1.0,
    };
    s.edit_study(|study| {
        study.variables = vec![variable(Parameter::NodeX(3)), variable(Parameter::NodeY(2))];
        study.goals = vec![path(3), path(2)];
    })
    .unwrap();
    assert_eq!(from_json(to_json(&s).as_bytes()).unwrap(), s);
    s.delete_node(3).unwrap();
    assert_eq!(s.study.variables, [variable(Parameter::NodeY(2))]);
    assert_eq!(s.study.goals, [path(2)]);
    s.study.variables[0].max = f64::NAN;
    assert!(s.compile().is_err(), "cannot be saved");
}

#[test]
fn dimensions_of_a_node_are_set_together() {
    use mc_edit::Parameter;
    let mut s = four_bar();
    let mut moved = s.clone();
    moved.move_node(2, [0.05, 0.12]).unwrap();
    s.set_parameters(&[(Parameter::NodeY(2), 0.12), (Parameter::NodeX(2), 0.05)])
        .unwrap();
    assert_eq!(s, moved);
    assert_eq!(s.parameter(Parameter::NodeY(2)), Some(0.12));
}

#[test]
fn deleting_an_end_of_a_link_deletes_the_tracks_on_it() {
    let (mut s, nr) = tracked();
    s.edit_track(nr, |t| t.body = Some(1)).unwrap();
    s.delete_node(1).unwrap();
    assert!(s.tracks.is_empty());
}

// --- drawings ----------------------------------------------------------------

#[test]
fn lines_that_touch_become_joined_beams() {
    let s = Sketch::from_lines(&[
        [[0.0, 0.0], [0.0, 0.1]],
        // Drawn with a small gap.
        [[0.000_01, 0.1], [0.3, 0.2]],
        // The first one again, backwards.
        [[0.0, 0.1], [0.0, 0.0]],
        // No length.
        [[0.3, 0.2], [0.3, 0.2]],
    ])
    .unwrap();
    assert_eq!((s.links.len(), s.nodes.len()), (2, 3));
    assert_eq!(s.links[1].nodes, [2, 3]);
    assert_consistent(&s);
    let many = vec![[[0.0, 0.0], [1.0, 0.0]]; mc_edit::MAX_LINES + 1];
    assert_eq!(
        Sketch::from_lines(&many).unwrap_err(),
        EditError::TooManyLines
    );
    assert_eq!(Sketch::from_lines(&[]).unwrap(), Sketch::default());
}

// --- joining nodes, typed lines, wheels ------------------------------------

#[test]
fn a_node_dropped_on_another_joins_it_in_one_step() {
    let mut s = driven_four_bar();
    // A second chain beside the four-bar, to be hung on node 3.
    s.add_link(
        LinkShape::Beam,
        End::Point([0.6, 0.3]),
        End::Point([0.8, 0.3]),
    )
    .unwrap();
    let (a, b) = (s.links[3].nodes[0], s.links[3].nodes[1]);
    s.set_support(a, false, true).unwrap();
    s.set_node_mass(a, 2.0).unwrap();
    s.set_node_mass(3, 1.0).unwrap();
    s.forces.push(Force {
        node: a,
        by: ForceBy::NodeX(a),
        rows: vec![[0.0, 5.0, 0.0]],
    });
    s.add_connector(End::Node(a), End::Node(1)).unwrap();
    let mut e = Editor::new(s.clone()).unwrap();
    let mut c = Canvas::default();
    assert!(c.press(&e, [0.6, 0.3], SNAP));
    c.drag(&mut e, [0.5, 0.3], SNAP);
    assert_eq!(c.target(e.sketch()), None);
    c.drag(&mut e, [0.351, 0.249], SNAP);
    assert_eq!(c.target(e.sketch()), Some([0.35, 0.25]));
    c.release(&mut e, [0.351, 0.249], SNAP).unwrap();

    let joined = e.sketch();
    assert_consistent(joined);
    assert!(joined.node(a).is_none());
    assert_eq!(joined.links[3].nodes, [3, b]);
    let node = joined.node(3).unwrap();
    assert_eq!((node.mass, node.fix_x, node.fix_y), (3.0, false, true));
    assert_eq!(joined.forces[0].node, 3);
    assert_eq!(joined.forces[0].by, ForceBy::NodeX(3));
    assert_eq!(joined.connectors[0].between, Between::Nodes([3, 1]));
    assert_eq!(c.selection(joined), Some(Selection::Node(3)));
    e.undo();
    assert_eq!(*e.sketch(), s);
}

#[test]
fn nodes_of_one_part_are_not_joined() {
    let mut s = four_bar();
    assert_eq!(s.merge_nodes(1, 2), Err(EditError::NodesJoined(1, 2)));
    assert_eq!(s.merge_nodes(1, 9), Err(EditError::UnknownNode(9)));
    s.merge_nodes(2, 2).unwrap();
    s.add_connector(End::Node(1), End::Node(3)).unwrap();
    assert_eq!(s.merge_nodes(3, 1), Err(EditError::NodesJoined(3, 1)));
}

#[test]
fn a_typed_length_or_direction_moves_the_free_end() {
    let mut s = four_bar();
    s.set_link_line(1, 0.2, 0.0).unwrap();
    let p = s.node(2).unwrap().pos();
    assert_abs_diff_eq!(p[0], 0.2, epsilon = 1e-12);
    assert_abs_diff_eq!(p[1], 0.0, epsilon = 1e-12);
    // Link 3 ends in a support, so its first node moves.
    assert_eq!(s.free_end(3), Some(0));
    s.set_link_line(3, 0.3, -PI / 2.0).unwrap();
    let p = s.node(3).unwrap().pos();
    assert_abs_diff_eq!(p[0], 0.4, epsilon = 1e-12);
    assert_abs_diff_eq!(p[1], 0.3, epsilon = 1e-12);
    for bad in [0.0, -1.0, f64::NAN] {
        assert_eq!(s.set_link_line(1, bad, 0.0), Err(EditError::BadLength(1)));
    }
    assert_consistent(&s);
}

/// Two gears on fixed centres that turn on their own.
fn gear_train() -> (Sketch, u32) {
    let mut s = Sketch::default();
    // A held link carries the centres.
    let frame = End::Point([0.0, 0.0]);
    s.add_link(LinkShape::Beam, frame, End::Point([0.3, 0.0]))
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.set_support(2, true, true).unwrap();
    let nr = s.add_gear(1, 2).unwrap();
    s.edit_gear(nr, |g| {
        if let Mesh::Gear { teeth, .. } = &mut g.mesh {
            *teeth = [20.0, 40.0];
        }
        g.inertia = [0.0, 3.0];
    })
    .unwrap();
    (s, nr)
}

#[test]
fn a_wheel_on_its_own_is_driven_and_has_inertia() {
    let (mut s, nr) = gear_train();
    let drive = s.add_wheel_drive(nr, 0).unwrap();
    assert_eq!(s.drive_of_wheel(nr, 0), Some(drive));
    assert_eq!(s.add_wheel_drive(nr, 0), Err(EditError::WheelDriven(1)));
    let step = Step {
        law: Law::Cycloidal,
        ..Step::linear(1.0, 40, TAU)
    };
    s.set_step(drive.element, 0, step).unwrap();
    // The held link is a redundant constraint, so the frame goes.
    s.delete_link(1).unwrap();
    assert_consistent(&s);
    assert_eq!(s.gears.len(), 1);
    assert_eq!(s.status(), Status::Ready);
    let project = s.compile().unwrap();
    assert_eq!(Sketch::from_project(&project).gears[0].inertia, [0.0, 3.0]);

    let motion = analyze(&project.mechanism).unwrap();
    let forces = mc_kineto::kinetostatics(&project.mechanism, &project.loads, &motion).unwrap();
    // The other wheel turns half as fast: its inertia counts a quarter.
    let angle = s.gear(nr).unwrap().wheel.angle;
    let k = project.mechanism.angle(angle).unwrap().0;
    let mut largest = 0.0f64;
    for (state, force) in motion.states.iter().zip(&forces.states) {
        assert_abs_diff_eq!(force.driving[0], 0.75 * state.qdd[k], epsilon = 1e-9);
        largest = largest.max(force.driving[0].abs());
    }
    assert!(largest > 1.0);

    s.remove_motion(drive);
    assert!(s.inputs.is_empty() && s.couplings.is_empty());
    s.add_wheel_drive(nr, 0).unwrap();
    s.delete_gear(nr).unwrap();
    assert!(s.inputs.is_empty() && s.couplings.is_empty() && s.angles.is_empty());
}

#[test]
fn the_drive_tool_works_on_the_rim_of_a_wheel() {
    let (s, nr) = gear_train();
    let mut e = Editor::new(s).unwrap();
    let mut c = with_tool(Tool::Drive);
    // The larger wheel: centre (0.3, 0), radius 0.2.
    c.click(&mut e, [0.3, 0.2], SNAP).unwrap();
    assert!(e.sketch().drive_of_wheel(nr, 1).is_some());
    assert_eq!(c.selection(e.sketch()), Some(Selection::Gear(nr)));
    e.undo();
    e.apply(|s| s.set_support(2, false, true)).unwrap();
    let refused = c.click(&mut e, [0.3, 0.2], SNAP);
    assert_eq!(refused, Err(EditError::WheelNeedsGround(2)));
}

#[test]
fn a_straight_track_closes_to_a_loop_and_is_saved() {
    let mut s = driven_four_bar();
    s.delete_link(3).unwrap();
    s.delete_link(2).unwrap();
    // The crank carries a block that slides along it in a round groove.
    let node = s.links[0].nodes[1];
    s.edit_link(1, |l| l.shape = LinkShape::Slider).unwrap();
    let nr = s.add_track(node, [0.0, -0.05]).unwrap();
    s.set_track_closed(nr, true).unwrap();
    let points = s.track_points(nr);
    assert_eq!(points.len(), 4);
    assert_eq!(points[0], [0.0, 0.1]);
    assert_consistent(&s);
    assert_eq!(s.status(), Status::Ready);
    let motion = analyze(&s.compile().unwrap().mechanism).unwrap();
    assert_eq!(motion.failure, None, "goes round");

    s.extend_track(nr, true).unwrap();
    assert_eq!(s.track_points(nr).len(), 5);
    assert_consistent(&s);
    let text = to_json(&s);
    assert_eq!(from_json(text.as_bytes()).unwrap(), s);
    assert_eq!(Sketch::from_project(&s.compile().unwrap()).tracks, s.tracks);

    s.set_track_closed(nr, false).unwrap();
    let curve = s.track_curve(nr);
    assert_ne!(curve.first(), curve.last());
}

#[test]
fn a_track_that_ends_at_its_node_can_be_closed() {
    let mut s = demo();
    let node = s.links[0].nodes[1];
    let nr = s.add_track(node, [0.0, -0.05]).unwrap();
    s.extend_track(nr, false).unwrap();
    s.remove_track_point(nr, 3).unwrap();
    for left in [3, 2] {
        assert_eq!(s.track_points(nr).len(), left);
        let mut closed = s.clone();
        closed.set_track_closed(nr, true).unwrap();
        assert_eq!(closed.track_points(nr).len(), 4, "a round loop");
        assert_consistent(&closed);
        s.remove_track_point(nr, 0).unwrap();
    }
}

#[test]
fn a_node_is_not_joined_with_the_link_that_carries_its_track_or_rack() {
    let mut s = four_bar();
    let node = s.add_link(
        LinkShape::Beam,
        End::Point([0.0, 1.0]),
        End::Point([1.0, 1.0]),
    );
    let node = s.link(node.unwrap()).unwrap().nodes[0];
    let end = s.link(2).unwrap().nodes[0];
    let mut on_track = s.clone();
    let track = on_track.add_track(node, [0.5, 1.5]).unwrap();
    on_track.edit_track(track, |t| t.body = Some(2)).unwrap();
    assert_eq!(
        on_track.merge_nodes(node, end),
        Err(EditError::NodesJoined(node, end))
    );
    s.add_rack(node, 2).unwrap();
    assert_eq!(
        s.merge_nodes(node, end),
        Err(EditError::NodesJoined(node, end))
    );
}
