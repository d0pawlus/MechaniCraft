//! The editable project model and its conversion to and from [`Project`].

use mc_core::{
    CoordId, CoordLabel, ElementKind, Mechanism, MechanismBuilder, ModeSystem, ModelError,
    SolveError, check_start,
};
use mc_kineto::{ElementInertia, ForceArg, ForceTable, LoadError, Loads, NodalForce, NodeMass};
use mc_motion::{CurveError, InputLaw, Profile, Segment};
use mc_samfile::Project;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::connector::{Connector, Torque};
use crate::gear::Gear;
use crate::lines::MAX_LINES;
use crate::study::Study;
use crate::track::Track;

/// Upper bound on the steps of a whole motion, to keep memory use bounded (the
/// importer has the same limit).
pub const MAX_STEPS: u32 = 1_000_000;
/// Upper bound on the parts of one motion.
pub const MAX_PARTS: usize = 1000;

/// Errors that make an edit or a file invalid. An unfinished mechanism is not
/// an error, see [`Status`].
#[derive(Debug, Clone, PartialEq, Error)]
pub enum EditError {
    #[error(transparent)]
    Model(#[from] ModelError),
    #[error(transparent)]
    Load(#[from] LoadError),
    #[error("node {0} does not exist")]
    UnknownNode(u32),
    #[error("link {0} does not exist")]
    UnknownLink(u32),
    #[error(
        "motion of element {0} needs a positive duration, a finite travel and 1 to {MAX_STEPS} steps in at most {MAX_PARTS} parts"
    )]
    BadMotion(u32),
    #[error("motion of element {element}: {why}")]
    BadCurve { element: u32, why: CurveError },
    #[error("the drives divide the motion into different parts")]
    UnevenParts,
    #[error("a motion needs at least one part")]
    LastPart,
    #[error("link {0} needs an end that is supported in x and y to carry a rotary drive")]
    DriveNeedsGround(u32),
    #[error("link {0} already has a drive")]
    AlreadyDriven(u32),
    #[error("link {0} has no drive")]
    NotDriven(u32),
    #[error("connector {0} does not exist")]
    UnknownConnector(u32),
    #[error("link {0} needs an end that is supported in x and y to be connected to the ground")]
    NoFixedEnd(u32),
    #[error("force table of spring {nr}: {why}")]
    BadSpringCurve { nr: u32, why: CurveError },
    #[error("torque table: {0}")]
    BadTorque(CurveError),
    #[error("gear {0} does not exist")]
    UnknownGear(u32),
    #[error(
        "gear {0} needs teeth numbers above zero, and different ones when one gear is inside the other"
    )]
    BadTeeth(u32),
    #[error("a number of the optimization is not finite")]
    BadStudy,
    #[error("track {0} does not exist")]
    UnknownTrack(u32),
    #[error("a gear needs two nodes, or a node and a link to roll on")]
    GearNeedsTarget,
    #[error("the drawing has more than {MAX_LINES} lines: keep only the lines of the links")]
    TooManyLines,
    #[error("nodes {0} and {1} belong to the same link, gear or connector and have to stay apart")]
    NodesJoined(u32, u32),
    #[error("the length of link {0} has to be above zero")]
    BadLength(u32),
    #[error("the centre of the wheel at node {0} needs supports in x and y to carry a drive")]
    WheelNeedsGround(u32),
    #[error("the wheel at node {0} already has a drive")]
    WheelDriven(u32),
    #[error("links {0} and {1} do not meet at a node")]
    NotAdjacent(u32, u32),
}

/// A node with its supports and point mass.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Node {
    pub nr: u32,
    pub x: f64,
    pub y: f64,
    pub fix_x: bool,
    pub fix_y: bool,
    pub mass: f64,
}

impl Node {
    pub fn pos(&self) -> [f64; 2] {
        [self.x, self.y]
    }
}

/// An element nodal angle. Links own their angles; the editor manages them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Angle {
    pub nr: u32,
    pub value: f64,
    pub fixed: bool,
}

/// How a link behaves along its axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LinkShape {
    /// Constant length.
    Beam,
    /// Free length.
    Slider,
}

impl LinkShape {
    /// Centre of gravity of a link that has no mass yet. The force solver
    /// supports a slider's mass at its first node only.
    pub(crate) fn default_cog(self) -> f64 {
        match self {
            LinkShape::Beam => 0.5,
            LinkShape::Slider => 0.0,
        }
    }
}

/// A beam or slider between two nodes, with its mass properties.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Link {
    pub nr: u32,
    pub shape: LinkShape,
    pub nodes: [u32; 2],
    pub angles: [u32; 2],
    pub mass: f64,
    /// Centre of gravity as a fraction of the length from the first node.
    pub cog: f64,
    /// Moment of inertia about the centre of gravity.
    pub inertia: f64,
}

/// A relation between two angles: a hinge or a rotary motor.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Coupling {
    pub nr: u32,
    pub motor: bool,
    pub angles: [u32; 2],
    /// Keeps the relative angle constant (a rigid joint).
    pub fixed: bool,
}

/// How one piece of a motion gets from its start to its end, see
/// [`Profile`]. All but the last two go from 0 to 1.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Law {
    #[default]
    Linear,
    Harmonic,
    Cycloidal,
    Polynomial,
    Trapezoidal {
        ramp: f64,
    },
    /// Cubic spline through points `[x, y]`; the range of `x` is stretched to
    /// the duration.
    Spline(Vec<[f64; 2]>),
    /// Samples `[t, u, v, a]`; the range of `t` is stretched to the duration.
    Table(Vec<[f64; 4]>),
}

/// One piece of a motion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Step {
    pub duration: f64,
    pub steps: u32,
    /// Factor applied to `law`: the distance moved, unless the law is a curve
    /// with its own values.
    pub travel: f64,
    #[serde(default)]
    pub law: Law,
}

/// A motion applied to an element (a link length or a coupling angle).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Input {
    pub element: u32,
    pub motion: Vec<Step>,
}

/// Uniform gravity; `angle` is the direction in radians.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gravity {
    pub value: f64,
    pub angle: f64,
}

/// What a force table is a function of.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ForceBy {
    Time,
    NodeX(u32),
    NodeY(u32),
}

/// Tabulated force on a node; rows are `[argument, value, angle]`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Force {
    pub node: u32,
    pub by: ForceBy,
    pub rows: Vec<[f64; 3]>,
}

/// An editable project. It may be unfinished, but [`Sketch::compile`] always
/// succeeds for a sketch held by an [`Editor`](crate::Editor).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sketch {
    pub nodes: Vec<Node>,
    pub angles: Vec<Angle>,
    pub links: Vec<Link>,
    pub couplings: Vec<Coupling>,
    pub inputs: Vec<Input>,
    pub gravity: Option<Gravity>,
    pub forces: Vec<Force>,
    #[serde(default)]
    pub torques: Vec<Torque>,
    #[serde(default)]
    pub connectors: Vec<Connector>,
    #[serde(default)]
    pub gears: Vec<Gear>,
    #[serde(default)]
    pub tracks: Vec<Track>,
    /// Formulas to plot, as text that may be wrong.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub formulas: Vec<String>,
    #[serde(default, skip_serializing_if = "Study::is_empty")]
    pub study: Study,
}

/// Whether a sketch can be animated, and if not, what is missing.
#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    /// Nothing drawn yet.
    Empty,
    /// More free motions than equations, `missing` in total.
    Loose { missing: usize, driven: bool },
    /// No free motion is left for a drive.
    Rigid,
    /// `excess` more constraints and drives than free motions.
    Overconstrained { excess: usize },
    /// The counts match, but one part is overconstrained and another loose,
    /// or the mechanism starts in a dead position.
    Singular,
    /// Any other reason, as reported by the solver.
    Invalid(String),
    /// The analysis can start.
    Ready,
}

impl std::fmt::Display for Status {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = |n: usize| if n == 1 { "" } else { "s" };
        match self {
            Status::Empty => write!(f, "Empty: draw the first link"),
            Status::Loose {
                missing: 1,
                driven: false,
            } => write!(f, "Add a drive: one motion is free"),
            Status::Loose {
                missing,
                driven: false,
            } => write!(
                f,
                "{missing} free motions: add supports or links, and a drive"
            ),
            Status::Loose {
                missing,
                driven: true,
            } => write!(
                f,
                "{missing} free motion{} left: add a support, a link or a drive",
                s(*missing)
            ),
            Status::Rigid => write!(
                f,
                "Rigid structure: free a support or remove a link before adding a drive"
            ),
            Status::Overconstrained { excess } => write!(
                f,
                "Overconstrained by {excess}: remove a support, a link or a drive"
            ),
            Status::Singular => write!(
                f,
                "Cannot move from this position: one part is overconstrained and another loose, or it is a dead centre"
            ),
            Status::Invalid(why) => write!(f, "Not solvable: {why}"),
            Status::Ready => write!(f, "Ready"),
        }
    }
}

impl Sketch {
    /// Editable copy of `project`. Numbers and values are kept as they are.
    pub fn from_project(project: &Project) -> Self {
        let mech = &project.mechanism;
        let loads = &project.loads;
        let mut sketch = Sketch::default();
        for c in &mech.coords {
            match c.label {
                CoordLabel::NodeX(nr) => {
                    let Some((_, y)) = mech.node(nr) else {
                        continue;
                    };
                    let y = &mech.coords[y.0];
                    sketch.nodes.push(Node {
                        nr,
                        x: c.value0,
                        y: y.value0,
                        fix_x: c.fixed,
                        fix_y: y.fixed,
                        mass: loads
                            .node_masses
                            .iter()
                            .filter(|m| m.node == nr)
                            .map(|m| m.mass)
                            .sum(),
                    });
                }
                CoordLabel::NodeY(_) | CoordLabel::Internal(_) => {}
                CoordLabel::Angle(nr) => sketch.angles.push(Angle {
                    nr,
                    value: c.value0,
                    fixed: c.fixed,
                }),
            }
        }
        for e in &mech.elements {
            let (shape, p, q, a, b) = match &e.kind {
                ElementKind::Beam { p, q, a, b } => (LinkShape::Beam, p, q, a, b),
                ElementKind::Slider { p, q, a, b } => (LinkShape::Slider, p, q, a, b),
                ElementKind::Hinge { a, b, fixed } | ElementKind::RotMotor { a, b, fixed } => {
                    sketch.couplings.push(Coupling {
                        nr: e.nr,
                        motor: matches!(e.kind, ElementKind::RotMotor { .. }),
                        angles: [number(mech, *a), number(mech, *b)],
                        fixed: *fixed,
                    });
                    continue;
                }
                ElementKind::Gear { .. } | ElementKind::Rack { .. } => {
                    sketch.gears.extend(Self::gear_from_element(mech, e));
                    continue;
                }
                ElementKind::Track { .. } => {
                    sketch.tracks.extend(Self::track_from_element(mech, e));
                    continue;
                }
            };
            let load = loads.element_inertias.iter().find(|i| i.element == e.nr);
            sketch.links.push(Link {
                nr: e.nr,
                shape,
                nodes: [number(mech, p[0]), number(mech, q[0])],
                angles: [number(mech, *a), number(mech, *b)],
                mass: load.map_or(0.0, |l| l.mass),
                cog: load.map_or(shape.default_cog(), |l| l.cog),
                inertia: load.map_or(0.0, |l| l.inertia),
            });
        }
        sketch.inputs = mech
            .inputs
            .iter()
            .map(|i| Input {
                element: i.element_nr,
                motion: i.law.segments.iter().map(Step::from_segment).collect(),
            })
            .collect();
        sketch.gravity = loads.gravity.map(|g| Gravity {
            value: g.value,
            angle: g.angle,
        });
        sketch.forces = loads
            .forces
            .iter()
            .map(|f| Force {
                node: f.node,
                by: ForceBy::from_load(f.arg),
                rows: f.table.rows().to_vec(),
            })
            .collect();
        sketch.torques = loads.torques.iter().map(Torque::from_load).collect();
        for i in &loads.angle_inertias {
            sketch.add_wheel_inertia(i.angle, i.inertia);
        }
        sketch.connectors = loads.connectors.iter().map(Connector::from_load).collect();
        sketch
    }

    /// Mechanism and loads described by the sketch.
    ///
    /// Fails on contradictions (duplicate or dangling numbers, links of zero
    /// length, invalid motions or loads), not on missing supports or drives.
    pub fn compile(&self) -> Result<Project, EditError> {
        let mut b = MechanismBuilder::new();
        for n in &self.nodes {
            b.node(n.nr, n.x, n.y, n.fix_x, n.fix_y);
        }
        for a in &self.angles {
            b.angle(a.nr, a.value, a.fixed);
        }
        for l in &self.links {
            let ([n1, n2], [a1, a2]) = (l.nodes, l.angles);
            match l.shape {
                LinkShape::Beam => b.beam(l.nr, n1, n2, a1, a2),
                LinkShape::Slider => b.slider(l.nr, n1, n2, a1, a2),
            };
        }
        for c in &self.couplings {
            if c.motor {
                b.rot_motor(c.nr, c.angles[0], c.angles[1], c.fixed);
            } else {
                b.hinge(c.nr, c.angles[0], c.angles[1], c.fixed);
            }
        }
        self.build_gears(&mut b)?;
        self.build_tracks(&mut b)?;
        for i in &self.inputs {
            if !is_valid_motion(&i.motion) {
                return Err(EditError::BadMotion(i.element));
            }
            let segments = i
                .motion
                .iter()
                .map(Step::to_segment)
                .collect::<Result<_, _>>()
                .map_err(|why| EditError::BadCurve {
                    element: i.element,
                    why,
                })?;
            b.input(i.element, InputLaw { segments });
        }
        // Links without mass are left out of the loads, so check them here: the
        // value is kept, and JSON cannot hold a non-finite one.
        if let Some(l) = self.links.iter().find(|l| !(0.0..=1.0).contains(&l.cog)) {
            return Err(LoadError::CogOutOfRange {
                element: l.nr,
                cog: l.cog,
            }
            .into());
        }
        if !self.study.is_finite() {
            return Err(EditError::BadStudy);
        }
        let mechanism = b.build()?;
        let loads = self.loads()?;
        loads.validate(&mechanism)?;
        Ok(Project { mechanism, loads })
    }

    fn loads(&self) -> Result<Loads, EditError> {
        let node_masses = self
            .nodes
            .iter()
            .filter(|n| n.mass != 0.0)
            .map(|n| NodeMass {
                node: n.nr,
                mass: n.mass,
            })
            .collect();
        let element_inertias = self
            .links
            .iter()
            .filter(|l| l.mass != 0.0 || l.inertia != 0.0)
            .map(|l| ElementInertia {
                element: l.nr,
                mass: l.mass,
                cog: l.cog,
                inertia: l.inertia,
            })
            .collect();
        let forces = self
            .forces
            .iter()
            .map(|f| {
                Ok(NodalForce {
                    node: f.node,
                    arg: f.by.to_load(),
                    table: ForceTable::new(f.rows.clone())?,
                })
            })
            .collect::<Result<_, LoadError>>()?;
        Ok(Loads {
            node_masses,
            element_inertias,
            angle_inertias: self.wheel_inertias(),
            gravity: self.gravity.map(|g| mc_kineto::Gravity {
                value: g.value,
                angle: g.angle,
            }),
            forces,
            torques: self
                .torques
                .iter()
                .map(Torque::to_load)
                .collect::<Result<_, _>>()?,
            connectors: self
                .connectors
                .iter()
                .map(Connector::to_load)
                .collect::<Result<_, _>>()?,
        })
    }

    /// Whether the sketch can be animated, and what it still needs. Costs one
    /// matrix factorisation, independent of the number of time steps.
    pub fn status(&self) -> Status {
        if self.links.is_empty() && self.gears.is_empty() {
            return Status::Empty;
        }
        let mechanism = match self.compile() {
            Ok(project) => project.mechanism,
            Err(err) => return Status::Invalid(err.to_string()),
        };
        // Counted first, because `check_start` stops at a missing input and
        // would not say that supports are missing too.
        let driven = !mechanism.inputs.is_empty();
        match ModeSystem::new(&mechanism) {
            Ok(_) if !driven => return Status::Rigid,
            Ok(_) => {}
            Err(SolveError::NotSquare {
                equations,
                unknowns,
            }) => {
                return if unknowns > equations {
                    Status::Loose {
                        missing: unknowns - equations,
                        driven,
                    }
                } else {
                    Status::Overconstrained {
                        excess: equations - unknowns,
                    }
                };
            }
            Err(err) => return Status::Invalid(err.to_string()),
        }
        match check_start(&mechanism) {
            Ok(()) => Status::Ready,
            Err(SolveError::Singular { .. }) => Status::Singular,
            Err(err) => Status::Invalid(err.to_string()),
        }
    }

    pub fn node(&self, nr: u32) -> Option<&Node> {
        self.nodes.iter().find(|n| n.nr == nr)
    }

    pub fn link(&self, nr: u32) -> Option<&Link> {
        self.links.iter().find(|l| l.nr == nr)
    }

    /// End points of link `nr`.
    pub fn link_ends(&self, nr: u32) -> Option<[[f64; 2]; 2]> {
        let link = self.link(nr)?;
        Some([
            self.node(link.nodes[0])?.pos(),
            self.node(link.nodes[1])?.pos(),
        ])
    }
}

impl ForceBy {
    pub(crate) fn from_load(arg: ForceArg) -> Self {
        match arg {
            ForceArg::Time => Self::Time,
            ForceArg::NodeX(n) => Self::NodeX(n),
            ForceArg::NodeY(n) => Self::NodeY(n),
        }
    }

    pub(crate) fn to_load(self) -> ForceArg {
        match self {
            Self::Time => ForceArg::Time,
            Self::NodeX(n) => ForceArg::NodeX(n),
            Self::NodeY(n) => ForceArg::NodeY(n),
        }
    }

    /// The node whose position it depends on.
    pub(crate) fn node(self) -> Option<u32> {
        match self {
            Self::Time => None,
            Self::NodeX(n) | Self::NodeY(n) => Some(n),
        }
    }
}

impl Link {
    /// End indices at which two links meet.
    pub(crate) fn meets(&self, other: &Self) -> Option<[usize; 2]> {
        (0..2)
            .flat_map(|i| (0..2).map(move |j| [i, j]))
            .find(|&[i, j]| self.nodes[i] == other.nodes[j])
    }
}

impl Law {
    fn from_profile(profile: &Profile) -> Self {
        match profile {
            Profile::Linear => Self::Linear,
            Profile::Harmonic => Self::Harmonic,
            Profile::Cycloidal => Self::Cycloidal,
            Profile::Polynomial => Self::Polynomial,
            Profile::Trapezoidal { ramp } => Self::Trapezoidal { ramp: *ramp },
            Profile::Spline(curve) => Self::Spline(curve.points().to_vec()),
            Profile::Table(table) => Self::Table(table.rows().to_vec()),
        }
    }

    fn to_profile(&self) -> Result<Profile, CurveError> {
        match self {
            Self::Linear => Ok(Profile::Linear),
            Self::Harmonic => Ok(Profile::Harmonic),
            Self::Cycloidal => Ok(Profile::Cycloidal),
            Self::Polynomial => Ok(Profile::Polynomial),
            Self::Trapezoidal { ramp } => Profile::trapezoidal(*ramp),
            Self::Spline(points) => Profile::spline(points.clone()),
            Self::Table(rows) => Profile::table(rows.clone()),
        }
    }
}

impl Step {
    /// Constant-velocity piece.
    pub fn linear(duration: f64, steps: u32, travel: f64) -> Self {
        Self {
            duration,
            steps,
            travel,
            law: Law::Linear,
        }
    }

    fn from_segment(segment: &Segment) -> Self {
        Self {
            duration: segment.duration,
            steps: segment.steps,
            travel: segment.displacement,
            law: Law::from_profile(&segment.profile),
        }
    }

    fn to_segment(&self) -> Result<Segment, CurveError> {
        Ok(Segment {
            duration: self.duration,
            steps: self.steps,
            displacement: self.travel,
            profile: self.law.to_profile()?,
        })
    }

    fn is_valid(&self) -> bool {
        self.duration.is_finite()
            && self.duration > 0.0
            && self.travel.is_finite()
            && self.steps >= 1
    }
}

/// Node or angle number behind a coordinate of a validated mechanism.
pub(crate) fn number(mech: &Mechanism, id: CoordId) -> u32 {
    match mech.coords[id.0].label {
        CoordLabel::NodeX(nr)
        | CoordLabel::NodeY(nr)
        | CoordLabel::Angle(nr)
        | CoordLabel::Internal(nr) => nr,
    }
}

fn is_valid_motion(motion: &[Step]) -> bool {
    let steps: u64 = motion.iter().map(|s| u64::from(s.steps)).sum();
    (1..=MAX_PARTS).contains(&motion.len())
        && motion.iter().all(Step::is_valid)
        && steps <= u64::from(MAX_STEPS)
}
