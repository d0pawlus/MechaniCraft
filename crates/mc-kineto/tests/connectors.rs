//! Springs, dampers, friction and torques against the energy balance of a
//! slider-crank without masses.

use approx::assert_abs_diff_eq;
use mc_core::{Mechanism, MechanismBuilder, Trajectory, analyze};
use mc_kineto::{
    AngleTorque, Between, Connector, ConnectorError, ConnectorLaw, Curve, ForceArg, KinetoError,
    LoadError, Loads, kinetostatics,
};
use mc_motion::{InputLaw, Profile, Segment};

/// Crank 0.1 m about (0, 0.05), rod 0.35 m, slider on y = 0, one turn that
/// starts and stops smoothly. Node 4 is a fixed point.
fn slider_crank() -> (Mechanism, Trajectory) {
    let (r, l, e) = (0.1, 0.35, 0.05);
    let x3 = r + f64::sqrt(l * l - e * e);
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, e, true, true)
        .node(2, r, e, false, false)
        .node(3, x3, 0.0, false, true)
        .node(4, 0.7, 0.2, true, true)
        .angle(1001, 0.4, false)
        .angle(1002, 0.0, false)
        .angle(1003, 0.0, false)
        .angle(1004, -0.3, false)
        .angle(1005, 0.0, true)
        .beam(1, 1, 2, 1001, 1002)
        .beam(2, 2, 3, 1003, 1004)
        .rot_motor(3, 1005, 1001, false)
        .input(
            3,
            InputLaw {
                segments: vec![Segment {
                    profile: Profile::Cycloidal,
                    ..Segment::linear(2.0, 2000, std::f64::consts::TAU)
                }],
            },
        );
    let mech = b.build().unwrap();
    let traj = analyze(&mech).unwrap();
    assert!(traj.failure.is_none());
    (mech, traj)
}

fn with(law: ConnectorLaw, between: Between) -> Loads {
    Loads {
        connectors: vec![Connector {
            nr: 10,
            between,
            law,
        }],
        ..Loads::default()
    }
}

/// Length and rotation of the connector ends, computed here on purpose.
fn extension(mech: &Mechanism, q: &[f64], between: Between) -> f64 {
    match between {
        Between::Nodes(a, b) => {
            let ((ax, ay), (bx, by)) = (mech.node(a).unwrap(), mech.node(b).unwrap());
            (q[bx.0] - q[ax.0]).hypot(q[by.0] - q[ay.0])
        }
        Between::Angles(a, b) => {
            let turn = |nr| {
                let id = mech.angle(nr).unwrap();
                q[id.0] - mech.coords[id.0].value0
            };
            turn(b) - turn(a)
        }
    }
}

const ENDS: [Between; 3] = [
    Between::Nodes(2, 4),
    Between::Nodes(1, 3),
    Between::Angles(1002, 1003),
];

/// The drive must supply what the connector stores.
fn assert_stores(law: ConnectorLaw, between: Between, energy: impl Fn(f64) -> f64) {
    let (mech, traj) = slider_crank();
    let ft = kinetostatics(&mech, &with(law, between), &traj).unwrap();
    assert!(ft.failure.is_none(), "{:?}", ft.failure);
    let stored: Vec<f64> = traj
        .states
        .iter()
        .map(|s| energy(extension(&mech, &s.q, between)))
        .collect();
    let largest = ft
        .states
        .iter()
        .map(|s| s.power[0].abs())
        .fold(0.0, f64::max);
    assert!(largest > 0.1, "the connector does work: {largest}");
    for k in 1..traj.states.len() - 1 {
        let dt = traj.states[k + 1].t - traj.states[k - 1].t;
        let rate = (stored[k + 1] - stored[k - 1]) / dt;
        assert_abs_diff_eq!(ft.states[k].power[0], rate, epsilon = 1e-4 * largest);
    }
}

#[test]
fn springs_return_what_they_take() {
    for between in ENDS {
        let spring = ConnectorLaw::Spring {
            stiffness: 300.0,
            free: 0.2,
        };
        assert_stores(spring, between, |e| 150.0 * (e - 0.2) * (e - 0.2));
    }
}

#[test]
fn spring_curve_equals_the_spring_it_describes() {
    let (mech, traj) = slider_crank();
    let curve = Curve::new(vec![[0.0, -60.0], [5.0, 1440.0]]).unwrap();
    let spring = ConnectorLaw::Spring {
        stiffness: 300.0,
        free: 0.2,
    };
    let run = |law| kinetostatics(&mech, &with(law, ENDS[0]), &traj).unwrap();
    let (a, b) = (run(ConnectorLaw::SpringCurve(curve)), run(spring));
    for (a, b) in a.states.iter().zip(&b.states) {
        assert_abs_diff_eq!(a.driving[0], b.driving[0], epsilon = 1e-9);
    }
}

#[test]
fn gas_spring_returns_what_it_takes() {
    // Isothermal: the work to compress it is F·h·ln(h / (h - x)).
    let gas = ConnectorLaw::GasSpring {
        force: 80.0,
        length: 0.8,
        column: 1.0,
        exponent: 1.0,
    };
    assert_stores(gas, Between::Nodes(2, 4), |e| {
        -80.0 * f64::ln(1.0 - (0.8 - e))
    });
}

#[test]
fn over_compressed_gas_spring_stops_the_analysis_with_its_number() {
    let (mech, traj) = slider_crank();
    let gas = ConnectorLaw::GasSpring {
        force: 80.0,
        length: 0.8,
        column: 0.1,
        exponent: 1.3,
    };
    let ft = kinetostatics(&mech, &with(gas, Between::Nodes(2, 4)), &traj).unwrap();
    assert!(
        matches!(ft.failure, Some(KinetoError::Compressed { nr: 10, .. })),
        "{:?}",
        ft.failure
    );
}

#[test]
fn dampers_and_friction_only_take() {
    let (mech, traj) = slider_crank();
    for between in ENDS {
        for (law, heat) in [
            (
                ConnectorLaw::Damper { damping: 12.0 },
                (|v: f64| 12.0 * v * v) as fn(f64) -> f64,
            ),
            (
                ConnectorLaw::Friction {
                    force: 12.0,
                    speed: 1e-4,
                },
                |v: f64| 12.0 * v.abs(),
            ),
        ] {
            let ft = kinetostatics(&mech, &with(law, between), &traj).unwrap();
            for k in 1..traj.states.len() - 1 {
                let (a, b) = (&traj.states[k - 1], &traj.states[k + 1]);
                let e = |q: &[f64]| extension(&mech, q, between);
                let v = (e(&b.q) - e(&a.q)) / (b.t - a.t);
                // Friction is smoothed near a standstill.
                if v.abs() > 1e-2 {
                    let heat = heat(v);
                    assert_abs_diff_eq!(ft.states[k].power[0], heat, epsilon = 1e-4 * (1.0 + heat));
                }
            }
        }
    }
}

#[test]
fn torque_on_the_crank_is_carried_by_the_drive() {
    let (mech, traj) = slider_crank();
    let loads = Loads {
        torques: vec![AngleTorque {
            angle: 1002,
            arg: ForceArg::Time,
            curve: Curve::new(vec![[0.0, 1.0], [2.0, 5.0]]).unwrap(),
        }],
        ..Loads::default()
    };
    let ft = kinetostatics(&mech, &loads, &traj).unwrap();
    for s in &ft.states {
        assert_abs_diff_eq!(s.driving[0], -(1.0 + 2.0 * s.t), epsilon = 1e-9);
    }
}

#[test]
fn measures_match_differences_and_forces_are_reported() {
    let (mech, traj) = slider_crank();
    for between in ENDS {
        let at = |k: usize| {
            let s = &traj.states[k];
            between.measure(&mech, &s.q, &s.qd, &s.qdd).unwrap()
        };
        for k in 1..traj.states.len() - 1 {
            let dt = traj.states[k + 1].t - traj.states[k - 1].t;
            let (a, m, b) = (at(k - 1), at(k), at(k + 1));
            assert_abs_diff_eq!(
                m.value,
                extension(&mech, &traj.states[k].q, between),
                epsilon = 1e-12
            );
            assert_abs_diff_eq!((b.value - a.value) / dt, m.rate, epsilon = 1e-4);
            assert_abs_diff_eq!((b.rate - a.rate) / dt, m.accel, epsilon = 1e-3);
        }
    }
    let damper = with(ConnectorLaw::Damper { damping: 3.0 }, ENDS[0]);
    let ft = kinetostatics(&mech, &damper, &traj).unwrap();
    let s = &traj.states[700];
    let rate = ENDS[0].measure(&mech, &s.q, &s.qd, &s.qdd).unwrap().rate;
    assert_abs_diff_eq!(ft.states[700].connectors[0], 3.0 * rate, epsilon = 1e-12);
}

#[test]
fn unusable_connectors_are_rejected() {
    let (mech, _) = slider_crank();
    let nodes = Between::Nodes(2, 4);
    let spring = |stiffness| ConnectorLaw::Spring {
        stiffness,
        free: 0.1,
    };
    let why = |law, between| match with(law, between).validate(&mech) {
        Err(LoadError::Connector { nr: 10, why }) => why,
        other => panic!("{other:?}"),
    };
    assert_eq!(why(spring(-1.0), nodes), ConnectorError::BadValue);
    assert_eq!(why(spring(f64::NAN), nodes), ConnectorError::BadValue);
    assert_eq!(
        why(spring(1.0), Between::Nodes(2, 2)),
        ConnectorError::SameEnds
    );
    let still = ConnectorLaw::Friction {
        force: 1.0,
        speed: 0.0,
    };
    assert_eq!(why(still, nodes), ConnectorError::NoTransition);
    let gas = |column| ConnectorLaw::GasSpring {
        force: 1.0,
        length: 0.5,
        column,
        exponent: 1.0,
    };
    assert_eq!(why(gas(0.0), nodes), ConnectorError::NoGas);
    assert_eq!(why(gas(1.0), ENDS[2]), ConnectorError::GasNeedsNodes);

    let unknown = with(spring(1.0), Between::Nodes(2, 99));
    assert_eq!(unknown.validate(&mech), Err(LoadError::UnknownNode(99)));
    let unknown = with(spring(1.0), Between::Angles(1001, 7));
    assert_eq!(unknown.validate(&mech), Err(LoadError::UnknownAngle(7)));
    let mut taken = with(spring(1.0), nodes);
    taken.connectors[0].nr = 3;
    assert_eq!(taken.validate(&mech), Err(LoadError::DuplicateNumber(3)));
    assert!(!with(ConnectorLaw::Sensor, nodes).is_empty());
}

#[test]
fn gears_pass_a_torque_on_with_their_ratio() {
    let law = InputLaw {
        segments: vec![Segment::linear(1.0, 20, 5.0)],
    };
    let mut b = MechanismBuilder::new();
    b.node(1, 0.0, 0.0, true, true)
        .node(2, 0.3, 0.0, true, true)
        .angle(10, 0.0, true)
        .angle(11, 0.0, false)
        .angle(12, 0.0, false)
        .rot_motor(1, 10, 11, false)
        .gear(2, [1, 2], [11, 12], [0.1, 0.2], false)
        .input(1, law);
    let mech = b.build().unwrap();
    let loads = Loads {
        torques: vec![AngleTorque {
            angle: 12,
            arg: ForceArg::Time,
            curve: Curve::new(vec![[0.0, 3.0]]).unwrap(),
        }],
        ..Loads::default()
    };
    let ft = kinetostatics(&mech, &loads, &analyze(&mech).unwrap()).unwrap();
    assert!(ft.failure.is_none());
    for s in &ft.states {
        // The second wheel turns back at half speed, helped by its torque.
        assert_abs_diff_eq!(s.driving[0], 1.5, epsilon = 1e-9);
    }
}
