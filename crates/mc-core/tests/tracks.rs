//! Nodes guided along curves.

use approx::assert_abs_diff_eq;
use mc_core::{Mechanism, MechanismBuilder, ModelError, SolveError, Trajectory, analyze};
use mc_motion::{InputLaw, Segment};

fn drive(travel: f64) -> InputLaw {
    InputLaw {
        segments: vec![Segment::linear(1.0, 100, travel)],
    }
}

fn run(b: &MechanismBuilder) -> (Mechanism, Trajectory) {
    let mech = b.build().unwrap();
    let traj = analyze(&mech).unwrap();
    (mech, traj)
}

/// Crank 0.1 at the origin and a rod 0.3 whose end is guided by `track`.
fn slider_crank(track: impl FnOnce(&mut MechanismBuilder)) -> MechanismBuilder {
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.0, true, true)
        .node(2, 0.1, 0.0, false, false)
        .node(3, 0.4, 0.0, false, false)
        .angle(10, 0.0, true)
        .angle(11, 0.0, false)
        .angle(12, 0.0, false)
        .angle(13, 0.0, false)
        .angle(14, 0.0, false)
        .beam(1, 1, 2, 11, 12)
        .beam(2, 2, 3, 13, 14)
        .rot_motor(3, 10, 11, false)
        .input(3, drive(std::f64::consts::TAU));
    track(&mut b);
    b
}

#[test]
fn straight_track_acts_like_a_support() {
    let (mech, traj) = run(&slider_crank(|b| {
        b.track(4, 3, None, vec![[0.1, 0.0], [0.5, 0.0]]);
    }));
    assert!(traj.failure.is_none(), "{:?}", traj.failure);
    let (x, y) = mech.node(3).unwrap();
    let a = mech.angle(11).unwrap();
    for s in &traj.states {
        let (sin, cos) = s.q[a.0].sin_cos();
        let root = (0.09 - 0.01 * sin * sin).sqrt();
        assert_abs_diff_eq!(s.q[x.0], 0.1 * cos + root, epsilon = 1e-10);
        assert_abs_diff_eq!(s.q[y.0], 0.0, epsilon = 1e-10);
    }
}

#[test]
fn motion_along_a_bend_is_consistent() {
    // Positions stay on the curve; velocity and acceleration are the time
    // derivatives of the positions.
    let points = vec![[0.1, 0.1], [0.25, 0.02], [0.4, 0.0], [0.5, 0.05]];
    let path = mc_core::Path::new(&points).unwrap();
    let b = slider_crank(|b| {
        b.track(4, 3, None, points);
    });
    let (mech, traj) = run(&b);
    assert!(traj.failure.is_none(), "{:?}", traj.failure);
    let x = mech.node(3).unwrap().0.0;
    let y = mech.node(3).unwrap().1.0;
    let h = 0.01;
    for w in traj.states.windows(3) {
        assert!(path.closest([w[1].q[x], w[1].q[y]]).1 < 1e-7);
        let v = (w[2].q[x] - w[0].q[x]) / (2.0 * h);
        assert_abs_diff_eq!(w[1].qd[x], v, epsilon = 2e-2);
        let a = (w[2].qd[x] - w[0].qd[x]) / (2.0 * h);
        assert_abs_diff_eq!(w[1].qdd[x], a, epsilon = 0.6);
    }
}

#[test]
fn track_turns_with_its_body() {
    // A slotted arm turning about the origin drives a node held by a radius
    // about (0.3, 0). The slot is a straight line through the pivot, so the
    // node stays on the line of the arm.
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.0, true, true)
        .node(2, 0.6, 0.0, false, false)
        .node(3, 0.4, 0.0, false, false)
        .node(4, 0.3, 0.0, true, true)
        .angle(10, 0.0, true)
        .angle(11, 0.0, false)
        .angle(12, 0.0, false)
        .angle(13, 0.0, false)
        .angle(14, 0.0, false)
        .beam(1, 1, 2, 11, 12)
        .beam(2, 4, 3, 13, 14)
        .rot_motor(3, 10, 11, false)
        .track(4, 3, Some((1, 11)), vec![[0.1, 0.0], [0.6, 0.0]])
        .input(3, drive(0.3));
    let (mech, traj) = run(&b);
    assert!(traj.failure.is_none(), "{:?}", traj.failure);
    let (x, y) = mech.node(3).unwrap();
    for s in &traj.states {
        let arm = s.q[mech.angle(11).unwrap().0];
        assert_abs_diff_eq!(s.q[y.0].atan2(s.q[x.0]), arm, epsilon = 1e-10);
        let radius = (s.q[x.0] - 0.3).hypot(s.q[y.0]);
        assert_abs_diff_eq!(radius, 0.1, epsilon = 1e-10);
    }
}

#[test]
fn running_off_the_end_stops_the_motion() {
    let (_, traj) = run(&slider_crank(|b| {
        b.track(4, 3, None, vec![[0.3, 0.0], [0.5, 0.0]]);
    }));
    assert!(matches!(
        traj.failure,
        Some(SolveError::OffTrack { element: 4, .. })
    ));
    assert!(!traj.states.is_empty());
}

#[test]
fn tracks_off_their_node_are_rejected() {
    let build = |points: Vec<[f64; 2]>| {
        slider_crank(|b| {
            b.track(4, 3, None, points);
        })
        .build()
    };
    let off = build(vec![[0.1, 0.1], [0.5, 0.1]]);
    assert_eq!(off, Err(ModelError::TrackMissesNode(4)));
    assert_eq!(build(vec![[0.4, 0.0]]), Err(ModelError::BadTrack(4)));
}

#[test]
fn a_node_goes_round_a_closed_track_twice() {
    // A radial guide on the driven arm, its block in an egg-shaped groove.
    let groove = vec![
        [0.2, 0.0],
        [0.1, 0.12],
        [-0.05, 0.1],
        [-0.1, 0.0],
        [-0.05, -0.1],
        [0.1, -0.12],
    ];
    let path = mc_core::Path::closed(&groove).unwrap();
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.0, true, true)
        .node(2, 0.2, 0.0, false, false)
        .angle(10, 0.0, true)
        .angle(11, 0.0, false)
        .angle(12, 0.0, false)
        .slider(1, 1, 2, 11, 12)
        .rot_motor(2, 10, 11, false)
        .input(
            2,
            InputLaw {
                segments: vec![Segment::linear(1.0, 400, 2.0 * std::f64::consts::TAU)],
            },
        )
        .closed_track(3, 2, None, groove);
    let (mech, traj) = run(&b);
    assert!(traj.failure.is_none(), "{:?}", traj.failure);
    let (x, y) = mech.node(2).unwrap();
    let at = |i: usize| [traj.states[i].q[x.0], traj.states[i].q[y.0]];
    for i in 0..=200 {
        assert!(path.closest(at(i)).1 < 1e-7);
        for axis in 0..2 {
            assert_abs_diff_eq!(at(i)[axis], at(i + 200)[axis], epsilon = 1e-9);
        }
    }
    let dt = traj.states[1].t;
    for w in traj.states.windows(3) {
        for k in [x.0, y.0] {
            let speed = (w[2].q[k] - w[0].q[k]) / (2.0 * dt);
            assert_abs_diff_eq!(w[1].qd[k], speed, epsilon = 2e-2);
        }
    }
}
