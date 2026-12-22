//! Rating the designs of a sketch.

use mc_core::analyze;
use mc_edit::{Aim, Bound, EditError, MAX_VARIABLES, Parameter, Sketch, Status};
use mc_kineto::kinetostatics;
use mc_view::{Channel, Formula, FormulaError, Quantity, Results, segment_distance};
use thiserror::Error;

use crate::search::Score;

/// Excess over a limit, relative to its value, that is rounding.
const LIMIT_TOL: f64 = 1e-9;
/// Score of a design that cannot be built or does not start.
const UNUSABLE: Score = Score {
    missing: 2.0,
    excess: 0.0,
    value: f64::INFINITY,
};

/// Reasons why an optimization cannot start.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum ProblemError {
    #[error("the mechanism does not move yet: {0}")]
    NotReady(Status),
    #[error("choose at least one dimension to change")]
    NoVariables,
    #[error("at most {MAX_VARIABLES} dimensions can change")]
    TooManyVariables,
    #[error("the range of {0} is empty")]
    EmptyRange(String),
    #[error("{0} is listed twice")]
    Repeated(String),
    #[error("add at least one goal")]
    NoGoals,
    #[error("the weight of a goal must be above zero")]
    BadWeight,
    #[error("a path needs at least one point")]
    NoPoints,
    #[error("\"{formula}\": {why}")]
    Formula { formula: String, why: FormulaError },
    #[error("\"{formula}\": forces cannot be computed: {why}")]
    Forces { formula: String, why: String },
    #[error(transparent)]
    Sketch(#[from] EditError),
}

/// A formula with its names looked up.
#[derive(Debug, Clone)]
struct Series {
    formula: Formula,
    quantities: Vec<Quantity>,
}

#[derive(Debug, Clone)]
enum Measure {
    Peak(Series),
    Rms(Series),
    Highest(Series),
    Path {
        x: Channel,
        y: Channel,
        points: Vec<[f64; 2]>,
    },
}

/// An optimization task ready to rate designs.
#[derive(Debug, Clone)]
pub struct Problem {
    sketch: Sketch,
    ranges: Vec<(Parameter, [f64; 2])>,
    goals: Vec<(f64, Measure)>,
    limits: Vec<(Series, Bound, f64)>,
    needs_forces: bool,
    /// Number of states of a complete motion.
    frames: usize,
}

impl Problem {
    /// Checks the study of `sketch`, which must be able to move.
    pub fn new(sketch: &Sketch) -> Result<Self, ProblemError> {
        match sketch.status() {
            Status::Ready => {}
            status => return Err(ProblemError::NotReady(status)),
        }
        let study = &sketch.study;
        let ranges = ranges(sketch)?;
        if study.goals.is_empty() {
            return Err(ProblemError::NoGoals);
        }
        let project = sketch.compile()?;
        let not_ready = |e: String| ProblemError::NotReady(Status::Invalid(e));
        let trajectory = analyze(&project.mechanism).map_err(|e| not_ready(e.to_string()))?;
        let forces = kinetostatics(&project.mechanism, &project.loads, &trajectory);
        let results = Results::new(&project, &trajectory, forces.as_ref().ok());

        let series = |text: &str| {
            let error = |why| ProblemError::Formula {
                formula: text.to_owned(),
                why,
            };
            let formula = Formula::parse(text).map_err(error)?;
            let mut quantities = Vec::new();
            for name in formula.names() {
                quantities.push(match (results.quantity(name), &forces) {
                    (Ok(q), _) => q,
                    // The name may be that of a force.
                    (Err(_), Err(why)) => {
                        return Err(ProblemError::Forces {
                            formula: text.to_owned(),
                            why: why.to_string(),
                        });
                    }
                    (Err(why), Ok(_)) => return Err(error(why)),
                });
            }
            Ok(Series {
                formula,
                quantities,
            })
        };
        let mut goals = Vec::new();
        for goal in &study.goals {
            if goal.weight.is_nan() || goal.weight <= 0.0 {
                return Err(ProblemError::BadWeight);
            }
            let measure = match &goal.aim {
                Aim::Peak(f) => Measure::Peak(series(f)?),
                Aim::Rms(f) => Measure::Rms(series(f)?),
                Aim::Highest(f) => Measure::Highest(series(f)?),
                Aim::Path { node, points } => {
                    if points.is_empty() {
                        return Err(ProblemError::NoPoints);
                    }
                    let axis = |a: &str| match results.quantity(&format!("{a}{node}")) {
                        Ok(Quantity::Channel(c)) => Ok(c),
                        _ => Err(ProblemError::Sketch(EditError::UnknownNode(*node))),
                    };
                    Measure::Path {
                        x: axis("x")?,
                        y: axis("y")?,
                        points: points.clone(),
                    }
                }
            };
            goals.push((goal.weight, measure));
        }
        let limits = study
            .limits
            .iter()
            .map(|l| Ok((series(&l.formula)?, l.bound, l.value)))
            .collect::<Result<Vec<_>, ProblemError>>()?;

        let measured = goals.iter().filter_map(|(_, m)| match m {
            Measure::Peak(s) | Measure::Rms(s) | Measure::Highest(s) => Some(s),
            Measure::Path { .. } => None,
        });
        let needs_forces = measured
            .chain(limits.iter().map(|(s, ..)| s))
            .flat_map(|s| &s.quantities)
            .any(|q| matches!(q, Quantity::Channel(c) if c.is_force()));
        // All drives have the same steps.
        let steps = sketch.inputs.first().map_or(0, |i| {
            let steps = i.motion.iter().map(|s| s.steps as usize);
            steps.sum()
        });
        Ok(Self {
            sketch: sketch.clone(),
            ranges,
            goals,
            limits,
            needs_forces,
            frames: steps + 1,
        })
    }

    /// The drawn design in the unit cube, moved into the ranges.
    pub fn start(&self) -> Vec<f64> {
        let position = |&(of, [min, max]): &(Parameter, [f64; 2])| {
            let value = self.sketch.parameter(of).unwrap_or(min);
            ((value - min) / (max - min)).clamp(0.0, 1.0)
        };
        self.ranges.iter().map(position).collect()
    }

    /// Dimensions at point `x` of the unit cube.
    pub fn parameters(&self, x: &[f64]) -> Vec<(Parameter, f64)> {
        let pairs = self.ranges.iter().zip(x);
        pairs
            .map(|(&(of, [min, max]), &u)| (of, min + u * (max - min)))
            .collect()
    }

    /// The sketch with the dimensions at point `x` of the unit cube.
    pub fn design(&self, x: &[f64]) -> Result<Sketch, EditError> {
        let mut sketch = self.sketch.clone();
        sketch.set_parameters(&self.parameters(x))?;
        Ok(sketch)
    }

    /// Rates point `x` of the unit cube.
    pub fn score(&self, x: &[f64]) -> Score {
        let Ok(project) = self.design(x).and_then(|s| s.compile()) else {
            return UNUSABLE;
        };
        let Ok(trajectory) = analyze(&project.mechanism) else {
            return UNUSABLE;
        };
        let mut solved = trajectory.states.len();
        let forces = if self.needs_forces {
            match kinetostatics(&project.mechanism, &project.loads, &trajectory) {
                Ok(forces) => {
                    solved = solved.min(forces.states.len());
                    Some(forces)
                }
                Err(_) => return UNUSABLE,
            }
        } else {
            None
        };
        if solved == 0 {
            return UNUSABLE;
        }
        self.rate(
            &Results::new(&project, &trajectory, forces.as_ref()),
            solved,
        )
    }

    fn rate(&self, results: &Results, solved: usize) -> Score {
        let samples = |s: &Series| results.evaluate(&s.formula, &s.quantities);
        let mut value = 0.0;
        for (weight, measure) in &self.goals {
            value += weight
                * match measure {
                    Measure::Peak(s) => largest(samples(s).iter().map(|p| p[1].abs())),
                    Measure::Highest(s) => largest(samples(s).iter().map(|p| p[1])),
                    Measure::Rms(s) => rms(&samples(s)),
                    Measure::Path { x, y, points } => {
                        let ys = results.samples(*y);
                        let xs = results.samples(*x).into_iter().zip(ys);
                        let path: Vec<_> = xs.map(|(x, y)| [x[1], y[1]]).collect();
                        path_deviation(points, &path)
                    }
                };
        }
        let mut excess = 0.0;
        for (series, bound, limit) in &self.limits {
            let sign = match bound {
                Bound::AtMost => 1.0,
                Bound::AtLeast => -1.0,
            };
            let size = if *limit == 0.0 { 1.0 } else { limit.abs() };
            let over = samples(series).into_iter().map(|p| sign * (p[1] - limit));
            let over = largest(over) / size;
            if over.is_nan() {
                excess = f64::INFINITY;
            } else if over > LIMIT_TOL {
                excess += over;
            }
        }
        Score {
            missing: self.frames.saturating_sub(solved) as f64 / self.frames as f64,
            excess,
            value,
        }
    }
}

fn ranges(sketch: &Sketch) -> Result<Vec<(Parameter, [f64; 2])>, ProblemError> {
    let variables = &sketch.study.variables;
    if variables.is_empty() {
        return Err(ProblemError::NoVariables);
    }
    if variables.len() > MAX_VARIABLES {
        return Err(ProblemError::TooManyVariables);
    }
    let mut out: Vec<(Parameter, [f64; 2])> = Vec::new();
    for v in variables {
        sketch
            .parameter(v.of)
            .ok_or(EditError::UnknownNode(v.of.node()))?;
        if v.min.partial_cmp(&v.max) != Some(std::cmp::Ordering::Less) {
            return Err(ProblemError::EmptyRange(v.of.to_string()));
        }
        if out.iter().any(|(of, _)| *of == v.of) {
            return Err(ProblemError::Repeated(v.of.to_string()));
        }
        out.push((v.of, [v.min, v.max]));
    }
    Ok(out)
}

/// Path of node `nr` as far as the mechanism moves; empty when it does not.
pub fn node_path(sketch: &Sketch, nr: u32) -> Vec<[f64; 2]> {
    let Some(mech) = sketch.compile().ok().map(|p| p.mechanism) else {
        return Vec::new();
    };
    let (Some((x, y)), Ok(trajectory)) = (mech.node(nr), analyze(&mech)) else {
        return Vec::new();
    };
    let states = trajectory.states.iter();
    states.map(|s| [s.q[x.0], s.q[y.0]]).collect()
}

/// Largest of `values`; NaN when one is undefined.
fn largest(values: impl Iterator<Item = f64>) -> f64 {
    values.fold(
        f64::NEG_INFINITY,
        |a, b| {
            if a.is_nan() || a > b { a } else { b }
        },
    )
}

/// Root mean square over time: parts of a motion can have different steps.
fn rms(samples: &[[f64; 2]]) -> f64 {
    let (&[[start, first], ..], &[.., [end, _]]) = (samples, samples) else {
        return f64::NAN;
    };
    if end <= start {
        return first.abs();
    }
    // Exact for values that change linearly within a step.
    let area = |w: &[[f64; 2]]| {
        let ([t0, a], [t1, b]) = (w[0], w[1]);
        (t1 - t0) * (a * a + a * b + b * b) / 3.0
    };
    (samples.windows(2).map(area).sum::<f64>() / (end - start)).sqrt()
}

/// Root mean square distance of `points` from the line through `path`. The
/// path may go further than the points.
pub fn path_deviation(points: &[[f64; 2]], path: &[[f64; 2]]) -> f64 {
    let distance = |p: [f64; 2]| {
        let single = path.first().map(|&q| segment_distance(p, q, q));
        let parts = path.windows(2).map(|w| segment_distance(p, w[0], w[1]));
        parts
            .chain(single)
            .fold(f64::INFINITY, |a, b| if b < a { b } else { a })
    };
    let sum: f64 = points.iter().map(|&p| distance(p).powi(2)).sum();
    (sum / points.len() as f64).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rms_counts_time_not_samples() {
        // 2 for one second in ten steps, 0 for one second in one step.
        let mut samples: Vec<_> = (0..=10).map(|i| [0.1 * f64::from(i), 2.0]).collect();
        samples.extend([[1.0, 0.0], [2.0, 0.0]]);
        assert!((rms(&samples) - 2f64.sqrt()).abs() < 1e-12);
        // A ramp from 0 to 1.
        assert!((rms(&[[0.0, 0.0], [1.0, 1.0]]) - (1.0f64 / 3.0).sqrt()).abs() < 1e-12);
    }

    #[test]
    fn deviation_is_measured_from_the_points() {
        let path = [[0.0, 0.0], [2.0, 0.0], [2.0, 5.0]];
        assert_eq!(path_deviation(&[[0.5, 0.0], [1.5, 0.0]], &path), 0.0);
        assert_eq!(
            path_deviation(&[[1.0, 1.0], [2.0, 1.0]], &path),
            0.5f64.sqrt()
        );
        // Standing still on one point does not reach the others.
        let still = path_deviation(&[[0.0, 0.0], [2.0, 0.0]], &[[0.0, 0.0]]);
        assert_eq!(still, 2f64.sqrt());
    }
}
