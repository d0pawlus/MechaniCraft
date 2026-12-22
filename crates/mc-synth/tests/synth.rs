//! Linkages made by the wizards do what was asked for.

use std::f64::consts::TAU;

use approx::assert_abs_diff_eq;
use mc_core::analyze;
use mc_edit::{Sketch, Status};
use mc_synth::{
    Design, Kind, Lengths, LineLinkage, Pivots, Pose, SynthError, angle_function, four_bar,
    straight_line, three_positions,
};

fn path(s: &Sketch, node: u32) -> Vec<[f64; 2]> {
    let mechanism = s.compile().unwrap().mechanism;
    let (x, y) = mechanism.node(node).unwrap();
    let trajectory = analyze(&mechanism).unwrap();
    assert_eq!(trajectory.failure, None);
    let states = trajectory.states.iter();
    states.map(|s| [s.q[x.0], s.q[y.0]]).collect()
}

fn assert_moves(design: &Design) -> Vec<[f64; 2]> {
    assert_eq!(design.sketch.status(), Status::Ready);
    path(&design.sketch, design.traced.unwrap())
}

fn lengths(ground: f64, crank: f64, coupler: f64, rocker: f64) -> Lengths {
    Lengths {
        ground,
        crank,
        coupler,
        rocker,
    }
}

#[test]
fn every_kind_of_four_bar_moves_within_its_limits() {
    for (l, kind, full) in [
        (lengths(4.0, 1.0, 3.5, 2.5), Kind::CrankRocker, true),
        (lengths(1.0, 3.0, 3.5, 4.0), Kind::DoubleCrank, true),
        (lengths(4.0, 2.5, 3.5, 1.0), Kind::RockerCrank, false),
        (lengths(4.0, 3.5, 1.0, 2.5), Kind::DoubleRocker, false),
        (lengths(4.0, 2.0, 2.5, 3.0), Kind::TripleRocker, false),
        (lengths(4.0, 2.0, 4.0, 2.0), Kind::ChangePoint, false),
    ] {
        assert_eq!(l.kind(), kind);
        assert_eq!(l.crank_range().is_none(), full, "{kind:?}");
        for crossed in [false, true] {
            let design = four_bar(l, crossed, Some([0.5, 0.3])).unwrap();
            assert_moves(&design);
            let travel = design.sketch.inputs[0].motion[0].travel;
            assert_eq!((travel - TAU).abs() < 1e-12, full);
        }
    }
}

#[test]
fn limits_are_where_the_linkage_jams() {
    let l = lengths(4.0, 2.0, 2.5, 3.0);
    let [low, high] = l.crank_range().unwrap();
    // The ends of coupler and rocker reach the crank only when stretched or
    // folded.
    let reach = |angle: f64| (4.0 - 2.0 * angle.cos()).hypot(2.0 * angle.sin());
    for angle in [low, high] {
        let r = reach(angle);
        assert!((r - 5.5).abs() < 1e-9 || (r - 0.5).abs() < 1e-9, "{r}");
    }
}

#[test]
fn a_tracer_on_a_joint_is_that_joint() {
    let l = lengths(4.0, 1.0, 3.5, 2.5);
    let design = four_bar(l, false, Some([1.0, 0.0])).unwrap();
    assert_eq!((design.traced, design.sketch.nodes.len()), (Some(3), 4));
    let on_line = four_bar(l, false, Some([0.5, 0.0])).unwrap();
    assert_eq!(on_line.traced, Some(5));
    assert_moves(&on_line);
}

#[test]
fn impossible_lengths_are_rejected() {
    let error = |l| four_bar(l, false, None).unwrap_err();
    assert_eq!(
        error(lengths(9.0, 1.0, 2.0, 3.0)),
        SynthError::CannotAssemble
    );
    assert_eq!(error(lengths(1.0, 0.0, 2.0, 2.0)), SynthError::BadLength);
    assert_eq!(
        error(lengths(f64::NAN, 1.0, 2.0, 2.0)),
        SynthError::NotFinite
    );
}

#[test]
fn straight_lines_are_straight_and_as_long_as_asked() {
    for kind in LineLinkage::ALL {
        let design = straight_line(kind, 0.3).unwrap();
        let mut path = assert_moves(&design);
        if kind == LineLinkage::Hoecken {
            // Straight during the first half of the turn.
            path.truncate(61);
        }
        let extent = |axis: usize| {
            let values = path.iter().map(|p| p[axis]);
            values.clone().fold(f64::MIN, f64::max) - values.fold(f64::MAX, f64::min)
        };
        let (long, short) = (extent(0).max(extent(1)), extent(0).min(extent(1)));
        assert_abs_diff_eq!(long, 0.3, epsilon = 1e-9);
        assert!(short < 0.006 * long, "{kind:?}: {}", short / long);
    }
}

/// Positions of the coupler of a known linkage.
fn poses() -> [Pose; 3] {
    let l = lengths(4.0, 1.0, 3.5, 2.5);
    let s = four_bar(l, false, Some([0.4, 0.5])).unwrap().sketch;
    let (a, b, p) = (path(&s, 2), path(&s, 3), path(&s, 5));
    [0, 20, 45].map(|i| Pose {
        at: p[i],
        angle: (b[i][1] - a[i][1]).atan2(b[i][0] - a[i][0]),
    })
}

fn assert_passes(design: &Design, poses: [Pose; 3]) {
    let path = assert_moves(design);
    for pose in poses {
        let nearest = path.windows(2).map(|w| {
            let mid = [0.5 * (w[0][0] + w[1][0]), 0.5 * (w[0][1] + w[1][1])];
            let to = |q: [f64; 2]| (q[0] - pose.at[0]).hypot(q[1] - pose.at[1]);
            to(w[0]).min(to(w[1])).min(to(mid))
        });
        let nearest = nearest.fold(f64::INFINITY, f64::min);
        assert!(nearest < 0.02, "{nearest}");
    }
}

#[test]
fn body_passes_three_positions() {
    let l = lengths(4.0, 1.0, 3.5, 2.5);
    let known = four_bar(l, false, Some([0.4, 0.5])).unwrap().sketch;
    let at = |nr| known.node(nr).unwrap().pos();
    // The known joints give the known supports back, and the other way round.
    let moving = three_positions(poses(), Pivots::Moving([at(2), at(3)])).unwrap();
    let ground = three_positions(poses(), Pivots::Ground([at(1), at(4)])).unwrap();
    for design in [moving, ground] {
        assert_eq!(design.notes, Vec::<String>::new());
        assert_passes(&design, poses());
        let mut found: Vec<[f64; 2]> = design.sketch.nodes.iter().map(|n| n.pos()).collect();
        for nr in 1..=5 {
            let i = found
                .iter()
                .position(|p| (p[0] - at(nr)[0]).hypot(p[1] - at(nr)[1]) < 1e-6)
                .expect("the known linkage");
            found.remove(i);
        }
    }
}

#[test]
fn positions_that_cannot_be_reached_are_reported() {
    // Shifted without turning: every joint moves on a line.
    let pose = |x: f64| Pose {
        at: [x, 0.0],
        angle: 0.0,
    };
    let straight = three_positions(
        [pose(0.0), pose(1.0), pose(2.0)],
        Pivots::Moving([[0.0, 1.0], [1.0, 1.0]]),
    );
    assert_eq!(straight.unwrap_err(), SynthError::OnALine("A"));
    // The same position three times.
    let same = three_positions([pose(0.0); 3], Pivots::Moving([[0.0, 1.0], [1.0, 1.0]]));
    assert!(same.is_err());
}

#[test]
fn output_angle_follows_the_function() {
    let l = lengths(4.0, 1.0, 3.5, 2.5);
    let known = four_bar(l, false, None).unwrap().sketch;
    let (a, b) = (path(&known, 2), path(&known, 3));
    let pairs = [0, 20, 45].map(|i| [a[i][1].atan2(a[i][0]), b[i][1].atan2(b[i][0] - 4.0)]);
    let design = angle_function(4.0, pairs).unwrap();
    assert_eq!(design.notes.len(), 1, "{:?}", design.notes);
    assert_moves(&design);
    for nr in 1..=4 {
        let (p, q) = (design.sketch.node(nr).unwrap(), known.node(nr).unwrap());
        assert_abs_diff_eq!(p.x, q.x, epsilon = 1e-6);
        assert_abs_diff_eq!(p.y, q.y, epsilon = 1e-6);
    }
    assert!(angle_function(4.0, [[0.0, 1.0]; 3]).is_err());
    assert!(angle_function(0.0, pairs).is_err());
}
