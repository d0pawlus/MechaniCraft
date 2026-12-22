//! Curves that belong to a motion: hodographs, evolutes and centrodes.
//!
//! They can run to infinity, so each consists of pieces: what is far away from
//! the mechanism is left out.

use mc_core::State;

use crate::document::Document;
use crate::scene::Bounds;

/// Points further from the mechanism than this many times its size are cut.
const REACH: f64 = 3.0;
/// Length of the largest velocity vector as a share of the mechanism's size.
const LONGEST: f64 = 0.4;

type Point = [f64; 2];

/// Parts of a curve without gaps.
pub type Pieces = Vec<Vec<Point>>;

/// Velocity of a node, drawn from its path.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Hodograph {
    /// Tips of the velocity vectors in every frame.
    pub tips: Vec<Point>,
    /// Metres drawn for 1 m/s.
    pub scale: f64,
}

/// Paths of the instant centre of rotation of a link.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Centrodes {
    /// On the ground.
    pub fixed: Pieces,
    /// On the link, which is placed as in the frame asked for. It rolls on
    /// the other one.
    pub moving: Pieces,
    /// Where they touch in that frame; `None` when it is far away.
    pub center: Option<Point>,
}

/// Position, velocity and acceleration of a node.
struct NodeState {
    p: Point,
    v: Point,
    a: Point,
}

/// A link as a moving body.
struct Body {
    p: Point,
    angle: f64,
    /// Angular velocity.
    omega: f64,
    /// Velocity at `p`.
    v: Point,
}

impl Document {
    fn size(&self) -> f64 {
        self.bounds()
            .map_or(0.0, |b| (b.max[0] - b.min[0]).max(b.max[1] - b.min[1]))
    }

    /// Whether a point is close enough to be drawn.
    fn reach(&self) -> impl Fn(Point) -> bool {
        let margin = REACH * self.size();
        let bounds = self.bounds().unwrap_or(Bounds {
            min: [0.0; 2],
            max: [0.0; 2],
        });
        move |p| (0..2).all(|i| p[i] >= bounds.min[i] - margin && p[i] <= bounds.max[i] + margin)
    }

    fn node_states(&self, nr: u32) -> Vec<NodeState> {
        let Some(node) = self.scene.nodes.iter().find(|n| n.nr == nr) else {
            return Vec::new();
        };
        let (x, y) = (node.x.0, node.y.0);
        let states = self.trajectory.states.iter();
        states
            .map(|s| NodeState {
                p: [s.q[x], s.q[y]],
                v: [s.qd[x], s.qd[y]],
                a: [s.qdd[x], s.qdd[y]],
            })
            .collect()
    }

    /// Velocity vectors of node `nr`; `None` when it does not move.
    pub fn hodograph(&self, nr: u32) -> Option<Hodograph> {
        let states = self.node_states(nr);
        let speeds = states.iter().map(|s| s.v[0].hypot(s.v[1]));
        let fastest = speeds.fold(0.0, f64::max);
        let scale = LONGEST * self.size() / fastest;
        if !scale.is_finite() || scale == 0.0 {
            return None;
        }
        let tip = |s: &NodeState| [s.p[0] + scale * s.v[0], s.p[1] + scale * s.v[1]];
        Some(Hodograph {
            tips: states.iter().map(tip).collect(),
            scale,
        })
    }

    /// Centres of curvature of the path of node `nr`.
    pub fn evolute(&self, nr: u32) -> Pieces {
        let points = self.node_states(nr).into_iter().map(|s| {
            let speed2 = s.v[0] * s.v[0] + s.v[1] * s.v[1];
            let bend = s.v[0] * s.a[1] - s.v[1] * s.a[0];
            let k = speed2 / bend;
            // A node at rest has no direction.
            (speed2 > 0.0).then_some((bend, [s.p[0] - k * s.v[1], s.p[1] + k * s.v[0]]))
        });
        pieces(points, self.reach())
    }

    /// Centrodes of link `element_nr`, the moving one placed in `frame`.
    /// `None` for an unknown link or frame.
    pub fn centrodes(&self, element_nr: u32, frame: usize) -> Option<Centrodes> {
        let bodies = self.bodies(element_nr)?;
        let now = bodies.get(frame)?;
        let near = self.reach();
        let centers: Vec<_> = bodies.iter().map(Body::center).collect();
        let placed = |(body, center): (&Body, &Option<(f64, Point)>)| {
            let (omega, c) = (*center)?;
            // Far points are cut where they are on the ground, so that the
            // moving centrode does not change its extent while it rolls.
            let c = Some(c).filter(|&c| near(c))?;
            let (sin, cos) = (now.angle - body.angle).sin_cos();
            let d = [c[0] - body.p[0], c[1] - body.p[1]];
            let turned = [cos * d[0] - sin * d[1], sin * d[0] + cos * d[1]];
            Some((omega, [now.p[0] + turned[0], now.p[1] + turned[1]]))
        };
        Some(Centrodes {
            fixed: pieces(centers.iter().copied(), &near),
            moving: pieces(bodies.iter().zip(&centers).map(placed), |_| true),
            center: centers[frame].map(|c| c.1).filter(|&c| near(c)),
        })
    }

    fn bodies(&self, element_nr: u32) -> Option<Vec<Body>> {
        let mut links = self.scene.links.iter();
        let link = links.find(|l| l.element_nr == element_nr)?;
        let node = |nr| self.scene.nodes.iter().find(|n| n.nr == nr);
        let (from, to) = (node(link.n1)?, node(link.n2)?);
        let body = |s: &State| {
            let of = |v: &[f64]| {
                let p = [v[from.x.0], v[from.y.0]];
                (p, [v[to.x.0] - p[0], v[to.y.0] - p[1]])
            };
            let ((p, d), (v, dv)) = (of(&s.q), of(&s.qd));
            Body {
                p,
                angle: d[1].atan2(d[0]),
                omega: (d[0] * dv[1] - d[1] * dv[0]) / (d[0] * d[0] + d[1] * d[1]),
                v,
            }
        };
        Some(self.trajectory.states.iter().map(body).collect())
    }
}

impl Body {
    /// Angular velocity and the point that is at rest, if it turns at all.
    fn center(&self) -> Option<(f64, Point)> {
        let c = [
            self.p[0] - self.v[1] / self.omega,
            self.p[1] + self.v[0] / self.omega,
        ];
        c.iter().all(|v| v.is_finite()).then_some((self.omega, c))
    }
}

/// Splits points where there is none, where they are not `near`, and where the
/// sign of their first value changes: there the curve passes infinity.
fn pieces(
    points: impl Iterator<Item = Option<(f64, Point)>>,
    near: impl Fn(Point) -> bool,
) -> Pieces {
    let mut pieces = Pieces::new();
    let mut last_sign = None;
    for point in points {
        let Some((sign, p)) = point.filter(|(_, p)| near(*p)) else {
            last_sign = None;
            continue;
        };
        let sign = sign > 0.0;
        match pieces.last_mut() {
            Some(piece) if last_sign == Some(sign) => piece.push(p),
            _ => pieces.push(vec![p]),
        }
        last_sign = Some(sign);
    }
    pieces.retain(|p| p.len() > 1);
    pieces
}
