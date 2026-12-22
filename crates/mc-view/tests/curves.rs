//! Hodographs, evolutes and centrodes of the demo slider-crank: crank from node
//! 1 at (0, 0.05) with length 0.1, slider node 3 on y = 0.

use mc_view::{Document, load};

const DEMO: &str = include_str!("../../../fixtures/demo/slider-crank.sam");

fn demo() -> Document {
    load("demo", DEMO.as_bytes()).unwrap()
}

fn distance(p: [f64; 2], q: [f64; 2]) -> f64 {
    (p[0] - q[0]).hypot(p[1] - q[1])
}

#[test]
fn velocity_is_at_a_right_angle_to_the_crank() {
    let doc = demo();
    let hodograph = doc.hodograph(2).unwrap();
    let path = doc.node_path(2);
    let support = doc.node_position(0, 1).unwrap();
    assert_eq!(hodograph.tips.len(), path.len());
    for (p, tip) in path.iter().zip(&hodograph.tips) {
        let dot = (tip[0] - p[0]) * (p[0] - support[0]) + (tip[1] - p[1]) * (p[1] - support[1]);
        assert!(dot.abs() < 1e-9);
    }
    // One turn in a second.
    let speed = std::f64::consts::TAU * distance(path[0], support);
    let drawn = distance(path[0], hodograph.tips[0]);
    assert!((drawn / hodograph.scale - speed).abs() < 1e-6 * speed);
    assert_eq!(doc.hodograph(1), None, "does not move");
    assert_eq!(doc.hodograph(99), None);
}

#[test]
fn a_circle_is_curved_around_its_centre() {
    let doc = demo();
    let support = doc.node_position(0, 1).unwrap();
    let evolute = doc.evolute(2);
    assert_eq!(evolute.len(), 1);
    assert!(evolute[0].iter().all(|&c| distance(c, support) < 1e-9));
    assert!(doc.evolute(3).is_empty(), "a straight line");
}

#[test]
fn the_crank_turns_about_its_support() {
    let doc = demo();
    let support = doc.node_position(0, 1).unwrap();
    let crank = doc.scene.links[0].element_nr;
    let c = doc.centrodes(crank, 10).unwrap();
    for piece in c.fixed.iter().chain(&c.moving) {
        assert!(piece.iter().all(|&p| distance(p, support) < 1e-9));
    }
    assert!(doc.centrodes(crank, 10_000).is_none());
    assert!(doc.centrodes(99, 0).is_none());
}

#[test]
fn centrodes_of_the_rod_touch_in_its_instant_centre() {
    let doc = demo();
    let rod = doc.scene.links[1].element_nr;
    let mut seen = 0;
    for frame in 0..doc.frame_count() {
        let c = doc.centrodes(rod, frame).unwrap();
        let Some(center) = c.center else {
            continue;
        };
        seen += 1;
        // The slider moves along x, so the centre is above or below it, and on
        // the line of the crank.
        let [support, joint, slider] = [1, 2, 3].map(|nr| doc.node_position(frame, nr).unwrap());
        assert!((center[0] - slider[0]).abs() < 1e-9);
        let cross = (joint[0] - support[0]) * (center[1] - support[1])
            - (joint[1] - support[1]) * (center[0] - support[0]);
        assert!(cross.abs() < 1e-9);
        for curve in [&c.fixed, &c.moving] {
            let nearest = curve.iter().flatten().map(|&p| distance(p, center));
            assert!(nearest.fold(f64::INFINITY, f64::min) < 1e-9);
        }
    }
    assert!(seen > doc.frame_count() / 2);
    // The rod stops turning twice per turn; the centre passes infinity there.
    let c = doc.centrodes(rod, 0).unwrap();
    assert!(c.fixed.len() >= 2);
    let size = doc.bounds().unwrap().max[0];
    assert!(c.fixed.iter().flatten().all(|p| p[1].abs() < 4.0 * size));
}
