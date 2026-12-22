//! Optimization of small mechanisms with a known answer.

use approx::assert_abs_diff_eq;
use mc_core::analyze;
use mc_edit::{Aim, Bound, End, Goal, Limit, LinkShape, Parameter, Sketch, Status, Step, Variable};
use mc_opt::{Method, Optimizer, Problem, ProblemError};

/// Steps of one turn: few, because tests run without compiler optimization.
const STEPS: u32 = 24;

/// Four-bar linkage 1-2-3-4 with a coupler point 5 on a rigid triangle 2-3-5.
fn four_bar(coupler_point: [f64; 2]) -> Sketch {
    let mut s = Sketch::default();
    let mut beam = |a, b| s.add_link(LinkShape::Beam, a, b).unwrap();
    let crank = beam(End::Point([0.0, 0.0]), End::Point([0.0, 0.1]));
    beam(End::Node(2), End::Point([0.3, 0.2]));
    beam(End::Node(3), End::Point([0.35, 0.0]));
    beam(End::Node(2), End::Point(coupler_point));
    beam(End::Node(5), End::Node(3));
    s.set_support(1, true, true).unwrap();
    s.set_support(4, true, true).unwrap();
    s.add_drive(crank).unwrap();
    let element = s.inputs[0].element;
    let turn = Step::linear(1.0, STEPS, std::f64::consts::TAU);
    s.set_step(element, 0, turn).unwrap();
    assert_eq!(s.status(), Status::Ready);
    s
}

fn path(s: &Sketch, node: u32) -> Vec<[f64; 2]> {
    let mech = s.compile().unwrap().mechanism;
    let (x, y) = mech.node(node).unwrap();
    let states = analyze(&mech).unwrap().states;
    states.iter().map(|s| [s.q[x.0], s.q[y.0]]).collect()
}

fn goal(aim: Aim) -> Goal {
    Goal { aim, weight: 1.0 }
}

fn around(of: Parameter, value: f64) -> Variable {
    Variable {
        of,
        min: value - 0.04,
        max: value + 0.04,
    }
}

fn run(s: &Sketch, method: Method) -> Optimizer {
    let mut optimizer = Optimizer::new(s, method, 1).unwrap();
    while optimizer.step() {}
    optimizer
}

#[test]
fn coupler_point_is_recovered_from_its_path() {
    let target = path(&four_bar([0.12, 0.26]), 5);
    let mut s = four_bar([0.15, 0.24]);
    s.study.variables = vec![
        around(Parameter::NodeX(5), 0.14),
        around(Parameter::NodeY(5), 0.25),
    ];
    s.study.goals = vec![goal(Aim::Path {
        node: 5,
        points: target,
    })];
    let optimizer = run(&s, Method::Local);
    let best = optimizer.best().unwrap();
    assert!(best.is_valid());
    assert!(best.value < 1e-6, "{best:?}");
    let design = optimizer.design().unwrap().unwrap();
    let [x, y] = design.node(5).unwrap().pos();
    assert_abs_diff_eq!(x, 0.12, epsilon = 1e-5);
    assert_abs_diff_eq!(y, 0.26, epsilon = 1e-5);
    assert_eq!(design.status(), Status::Ready);
    let history = optimizer.history();
    assert!(history.windows(2).all(|w| w[1].1.is_better(&w[0].1)));
    assert_eq!(history.last().unwrap().1, best);
}

#[test]
fn global_search_recovers_two_nodes() {
    let target = path(&four_bar([0.12, 0.26]), 5);
    let mut s = four_bar([0.17, 0.21]);
    s.move_node(4, [0.38, 0.02]).unwrap();
    s.study.variables = vec![
        around(Parameter::NodeX(4), 0.36),
        around(Parameter::NodeX(5), 0.14),
        around(Parameter::NodeY(5), 0.25),
    ];
    s.move_node(4, [0.38, 0.0]).unwrap();
    s.study.goals = vec![goal(Aim::Path {
        node: 5,
        points: target,
    })];
    let mut optimizer = Optimizer::new(&s, Method::Global, 1).unwrap();
    // Enough to be close; the last digits are tested elsewhere.
    while optimizer.best().is_none_or(|b| b.value > 1e-4) {
        assert!(optimizer.step(), "{:?}", optimizer.best());
    }
}

#[test]
fn forces_and_limits_are_taken_into_account() {
    // The torque that holds a mass against gravity grows with the arm, and
    // the arm must reach a height.
    let mut s = Sketch::default();
    let arm = s
        .add_link(
            LinkShape::Beam,
            End::Point([0.0, 0.0]),
            End::Point([0.5, 0.0]),
        )
        .unwrap();
    s.set_support(1, true, true).unwrap();
    s.add_drive(arm).unwrap();
    let drive = s.inputs[0].element;
    s.set_step(drive, 0, Step::linear(1.0, STEPS, std::f64::consts::PI))
        .unwrap();
    s.set_node_mass(2, 1.0).unwrap();
    s.gravity = Some(mc_edit::Gravity {
        value: 10.0,
        angle: -std::f64::consts::FRAC_PI_2,
    });
    s.study.variables = vec![Variable {
        of: Parameter::NodeX(2),
        min: 0.1,
        max: 1.0,
    }];
    s.study.goals = vec![goal(Aim::Peak(format!("DRV{drive} - x2'' * 0")))];
    s.study.limits = vec![Limit {
        formula: "hypot(x2 - x1, y2 - y1)".into(),
        bound: Bound::AtLeast,
        value: 0.3,
    }];
    let optimizer = run(&s, Method::Local);
    let best = optimizer.best().unwrap();
    assert!(best.is_valid(), "{best:?}");
    let (_, x) = optimizer.parameters()[0];
    assert_abs_diff_eq!(x, 0.3, epsilon = 1e-6);
    assert_abs_diff_eq!(best.value, 3.0, epsilon = 1e-5);
}

#[test]
fn designs_that_jam_later_are_better_than_those_that_jam_at_once() {
    let mut s = four_bar([0.15, 0.24]);
    s.study.variables = vec![Variable {
        of: Parameter::NodeY(2),
        min: 0.1,
        max: 0.4,
    }];
    s.study.goals = vec![goal(Aim::Highest("x5".into()))];
    let problem = Problem::new(&s).unwrap();
    let missing = |y: f64| problem.score(&[(y - 0.1) / 0.3]).missing;
    assert_eq!(missing(0.1), 0.0);
    let (little, much) = (missing(0.2), missing(0.35));
    assert!(
        0.0 < little && little < much && much <= 2.0,
        "{little} {much}"
    );
}

#[test]
fn mistakes_are_reported_before_the_start() {
    let ready = {
        let mut s = four_bar([0.15, 0.24]);
        s.study.variables = vec![around(Parameter::NodeX(5), 0.15)];
        s.study.goals = vec![goal(Aim::Rms("x5".into()))];
        s
    };
    assert!(Problem::new(&ready).is_ok());
    let error = |f: &dyn Fn(&mut Sketch)| {
        let mut s = ready.clone();
        f(&mut s);
        Problem::new(&s).unwrap_err().to_string()
    };
    assert_eq!(
        error(&|s| s.study.goals[0].aim = Aim::Rms("x99".into())),
        "\"x99\": unknown name x99"
    );
    assert_eq!(
        error(&|s| s.study.goals[0].aim = Aim::Rms("x5 +".into())),
        "\"x5 +\": formula ends too early"
    );
    assert_eq!(
        error(&|s| s.study.variables[0].max = 0.0),
        "the range of x5 is empty"
    );
    assert_eq!(
        error(&|s| s.study.variables.push(s.study.variables[0])),
        "x5 is listed twice"
    );
    assert_eq!(
        error(&|s| s.study.goals.clear()),
        ProblemError::NoGoals.to_string()
    );
    assert_eq!(
        error(&|s| s.study.variables.clear()),
        ProblemError::NoVariables.to_string()
    );
    assert!(error(&|s| s.inputs.clear()).contains("Add a drive"));
}
