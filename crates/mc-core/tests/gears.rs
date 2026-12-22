//! Gears, belts and racks against closed-form rotations.

use approx::assert_abs_diff_eq;
use mc_core::{ElementKind, Mechanism, MechanismBuilder, ModelError, Trajectory, analyze};
use mc_motion::{InputLaw, Segment};

const TURN: f64 = std::f64::consts::TAU;

fn drive(travel: f64) -> InputLaw {
    InputLaw {
        segments: vec![Segment::linear(1.0, 200, travel)],
    }
}

fn run(b: &MechanismBuilder) -> (Mechanism, Trajectory) {
    let mech = b.build().unwrap();
    let traj = analyze(&mech).unwrap();
    assert!(traj.failure.is_none(), "{:?}", traj.failure);
    (mech, traj)
}

/// Rotation of angle `nr` since the start, over the motion.
fn turns(mech: &Mechanism, traj: &Trajectory, nr: u32) -> Vec<f64> {
    let id = mech.angle(nr).unwrap().0;
    let start = mech.coords[id].value0;
    traj.states.iter().map(|s| s.q[id] - start).collect()
}

/// Fixed centres; wheel 11 is driven through `travel`, wheel 12 follows.
fn pair(radii: [f64; 2], same_way: bool, travel: f64) -> f64 {
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.0, true, true)
        .node(2, 0.3, 0.1, true, true)
        .angle(10, 0.0, true)
        .angle(11, 0.4, false)
        .angle(12, -0.3, false)
        .rot_motor(1, 10, 11, false)
        .gear(2, [1, 2], [11, 12], radii, same_way)
        .input(1, drive(travel));
    let (mech, traj) = run(&b);
    *turns(&mech, &traj, 12).last().unwrap()
}

#[test]
fn ratio_and_sense_of_fixed_wheels() {
    // External gears and crossed belts turn against each other.
    assert_abs_diff_eq!(
        pair([0.1, 0.2], false, 3.0 * TURN),
        -1.5 * TURN,
        epsilon = 1e-10
    );
    // Internal gears and open belts turn the same way, also with radii that
    // are equal or nearly so.
    assert_abs_diff_eq!(
        pair([0.1, 0.4], true, 3.0 * TURN),
        0.75 * TURN,
        epsilon = 1e-10
    );
    assert_abs_diff_eq!(
        pair([0.1, 0.1], true, -5.0 * TURN),
        -5.0 * TURN,
        epsilon = 1e-10
    );
    assert_abs_diff_eq!(
        pair([0.1, 0.101], true, 2.0 * TURN),
        2.0 / 1.01 * TURN,
        epsilon = 1e-10
    );
}

/// Carrier 1-2 of length 0.3 driven through `travel`; the wheel at node 1 is
/// held and the one at node 2 rolls on it. Returns the planet's rotation.
fn planet(radii: [f64; 2], same_way: bool, travel: f64) -> Vec<f64> {
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.0, true, true)
        .node(2, 0.3, 0.0, false, false)
        .angle(10, 0.0, true)
        .angle(11, 0.0, false)
        .angle(12, 0.0, false)
        .angle(20, 0.5, true)
        .angle(21, 0.0, false)
        .beam(1, 1, 2, 11, 12)
        .rot_motor(2, 10, 11, false)
        .gear(3, [1, 2], [20, 21], radii, same_way)
        .input(2, drive(travel));
    let (mech, traj) = run(&b);
    turns(&mech, &traj, 21)
}

#[test]
fn planet_turns_with_its_carrier_over_several_turns() {
    let travel = 3.0 * TURN;
    let external = planet([0.2, 0.1], false, travel);
    let internal = planet([0.4, 0.1], true, travel);
    let steps = external.len() - 1;
    for k in 0..=steps {
        let carrier = travel * k as f64 / steps as f64;
        assert_abs_diff_eq!(external[k], (1.0 + 0.2 / 0.1) * carrier, epsilon = 1e-9);
        assert_abs_diff_eq!(internal[k], (1.0 - 0.4 / 0.1) * carrier, epsilon = 1e-9);
    }
}

/// A wheel of radius 0.1 at (0, 0.1) driven through `turn`; the rack slides
/// along x on two rollers at `height`.
fn slide(height: f64, turn: f64) -> f64 {
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.1, true, true)
        .node(2, 0.0, height, false, true)
        .node(3, 0.5, height, false, true)
        .angle(10, 0.0, true)
        .angle(11, 0.0, false)
        .angle(12, 0.0, false)
        .angle(13, 0.0, false)
        .beam(1, 2, 3, 12, 13)
        .rot_motor(2, 10, 11, false)
        .rack(3, [1, 2], [11, 12], 0.0)
        .input(2, drive(turn));
    let (mech, traj) = run(&b);
    let x = mech.node(2).unwrap().0.0;
    traj.states.last().unwrap().q[x]
}

#[test]
fn rack_moves_by_the_rolled_length() {
    // Turning left pushes a rack below the wheel to the right, one above it to
    // the left.
    assert_abs_diff_eq!(slide(0.0, 2.0), 0.2, epsilon = 1e-10);
    assert_abs_diff_eq!(slide(0.2, 2.0), -0.2, epsilon = 1e-10);
}

#[test]
fn wheel_rolls_on_a_turning_rack() {
    // The rack turns about node 1; the wheel is carried by an arm of its own,
    // so it slides along the rack and rolls. Checked against d(roll) by hand:
    // relative rotation times radius equals the way along the rack.
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.0, true, true)
        .node(2, 0.6, 0.0, false, false)
        .node(3, 0.2, 0.1, true, true)
        .angle(10, 0.0, true)
        .angle(11, 0.0, false)
        .angle(12, 0.0, false)
        .angle(13, 0.0, false)
        .beam(1, 1, 2, 11, 12)
        .rot_motor(2, 10, 11, false)
        .rack(3, [3, 1], [13, 11], 0.0)
        .input(2, drive(-0.8));
    let (mech, traj) = run(&b);
    let (wheel, rack) = (turns(&mech, &traj, 13), turns(&mech, &traj, 11));
    for (w, r) in wheel.iter().zip(&rack) {
        let along = r.cos() * 0.2 + r.sin() * 0.1;
        assert_abs_diff_eq!(along + 0.1 * (w - r), 0.2, epsilon = 1e-12);
    }
}

#[test]
fn unusable_gears_are_rejected() {
    let base = || {
        let mut b = MechanismBuilder::new();
        b.node(1, 0.0, 0.0, true, true)
            .node(2, 0.3, 0.0, true, true)
            .angle(11, 0.0, false)
            .angle(12, 0.0, false);
        b
    };
    for radii in [
        [0.0, 0.1],
        [0.1, -0.1],
        [f64::NAN, 0.1],
        [0.1, f64::INFINITY],
    ] {
        let built = base().gear(5, [1, 2], [11, 12], radii, false).build();
        assert_eq!(built, Err(ModelError::BadGear(5)));
    }
    let same = base().gear(5, [1, 1], [11, 12], [0.1, 0.1], false).build();
    assert_eq!(same, Err(ModelError::BadGear(5)));
    let on_line = base().rack(6, [1, 2], [11, 12], 0.0).build();
    assert_eq!(on_line, Err(ModelError::WheelOnRack(6)));
    let driven = base()
        .gear(5, [1, 2], [11, 12], [0.1, 0.2], false)
        .input(5, drive(1.0))
        .build();
    assert_eq!(driven, Err(ModelError::NotDrivable(5)));
    let mut mech = base()
        .gear(5, [1, 2], [11, 12], [0.1, 0.2], false)
        .build()
        .unwrap();
    if let ElementKind::Gear { radii, .. } = &mut mech.elements[0].kind {
        radii[0] = 0.0;
    }
    assert_eq!(mech.validate(), Err(ModelError::BadGear(5)));
}
