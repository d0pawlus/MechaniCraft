//! Springs, dampers, friction and sensors.
//!
//! A connector acts between two nodes (along their distance) or between two
//! angles (against their relative rotation). It adds a force that depends on
//! the motion, but no constraint: the kinematics do not change.

use mc_core::{CoordId, Mechanism};
use mc_motion::CurveError;
use thiserror::Error;

/// Shorter distances have no usable direction.
const ZERO_LENGTH: f64 = 1e-12;

/// What a connector measures and acts on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Between {
    /// The distance between two nodes, in metres.
    Nodes(u32, u32),
    /// The rotation of the second angle against the first since the start, in
    /// radians.
    Angles(u32, u32),
}

/// Piecewise linear function, constant beyond its ends.
#[derive(Debug, Clone, PartialEq)]
pub struct Curve {
    rows: Vec<[f64; 2]>,
}

impl Curve {
    /// Function through `rows` `[x, y]` with increasing `x`. One row gives a
    /// constant.
    pub fn new(rows: Vec<[f64; 2]>) -> Result<Self, CurveError> {
        if rows.is_empty() {
            return Err(CurveError::TooFewRows);
        }
        for (i, row) in rows.iter().enumerate() {
            let finite = row[0].is_finite() && row[1].is_finite();
            if !finite || (i > 0 && row[0] <= rows[i - 1][0]) {
                return Err(CurveError::BadRow { row: i + 1 });
            }
        }
        Ok(Self { rows })
    }

    pub fn rows(&self) -> &[[f64; 2]] {
        &self.rows
    }

    pub fn eval(&self, x: f64) -> f64 {
        // `new` guarantees at least one row.
        match self.rows.partition_point(|r| r[0] <= x) {
            0 => self.rows[0][1],
            i if i == self.rows.len() => self.rows[i - 1][1],
            i => {
                let ([x0, y0], [x1, y1]) = (self.rows[i - 1], self.rows[i]);
                y0 + (y1 - y0) * (x - x0) / (x1 - x0)
            }
        }
    }
}

/// Force of a connector as a function of its length `e` and speed `ė`,
/// positive when it pulls its ends together (for angles: when it turns the
/// second angle back).
#[derive(Debug, Clone, PartialEq)]
pub enum ConnectorLaw {
    /// Measures only.
    Sensor,
    /// `stiffness · (e − free)`.
    Spring { stiffness: f64, free: f64 },
    /// Spring force from a table of `e`.
    SpringCurve(Curve),
    /// Gas spring that pushes with `force` when it is `length` long. Shorter by
    /// `x` it pushes with `force · (column / (column − x))^exponent`: `column`
    /// is the length of the enclosed gas.
    GasSpring {
        force: f64,
        length: f64,
        column: f64,
        exponent: f64,
    },
    /// `damping · ė`.
    Damper { damping: f64 },
    /// Constant `force` against the motion. Below about `speed` it falls
    /// smoothly to zero, so that standstill is defined.
    Friction { force: f64, speed: f64 },
}

/// Why a connector is not usable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub enum ConnectorError {
    #[error("its values must be finite and not negative")]
    BadValue,
    #[error("friction needs a transition speed above zero")]
    NoTransition,
    #[error("a gas spring needs a gas column and an exponent above zero")]
    NoGas,
    #[error("a gas spring acts between two nodes only")]
    GasNeedsNodes,
    #[error("it connects something to itself")]
    SameEnds,
}

impl ConnectorLaw {
    /// Force at length `e` and speed `rate`. Not finite when a gas spring is
    /// compressed beyond its gas column.
    pub fn force(&self, e: f64, rate: f64) -> f64 {
        match self {
            Self::Sensor => 0.0,
            Self::Spring { stiffness, free } => stiffness * (e - free),
            Self::SpringCurve(curve) => curve.eval(e),
            Self::GasSpring {
                force,
                length,
                column,
                exponent,
            } => {
                let left = column - (length - e);
                if left > 0.0 {
                    -force * (column / left).powf(*exponent)
                } else {
                    f64::NAN
                }
            }
            Self::Damper { damping } => damping * rate,
            Self::Friction { force, speed } => force * (rate / speed).tanh(),
        }
    }

    fn check(&self, between: Between) -> Result<(), ConnectorError> {
        let usable = |values: &[f64]| {
            if values.iter().all(|v| v.is_finite() && *v >= 0.0) {
                Ok(())
            } else {
                Err(ConnectorError::BadValue)
            }
        };
        match *self {
            Self::Sensor | Self::SpringCurve(_) => Ok(()),
            // A preload can point either way for angles.
            Self::Spring { stiffness, free } => match between {
                Between::Nodes(..) => usable(&[stiffness, free]),
                Between::Angles(..) => usable(&[stiffness, free.abs()]),
            },
            Self::GasSpring {
                force,
                length,
                column,
                exponent,
            } => {
                usable(&[force, length, column, exponent])?;
                if column == 0.0 || exponent == 0.0 {
                    return Err(ConnectorError::NoGas);
                }
                match between {
                    Between::Nodes(..) => Ok(()),
                    Between::Angles(..) => Err(ConnectorError::GasNeedsNodes),
                }
            }
            Self::Damper { damping } => usable(&[damping]),
            Self::Friction { force, speed } => {
                usable(&[force, speed])?;
                if speed > 0.0 {
                    Ok(())
                } else {
                    Err(ConnectorError::NoTransition)
                }
            }
        }
    }
}

/// A numbered connector. Numbers are shared with the mechanism's elements.
#[derive(Debug, Clone, PartialEq)]
pub struct Connector {
    pub nr: u32,
    pub between: Between,
    pub law: ConnectorLaw,
}

/// Length or rotation of a connector with its first two time derivatives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measure {
    pub value: f64,
    pub rate: f64,
    pub accel: f64,
}

impl Between {
    /// Coordinates it depends on; `None` when a number does not exist.
    fn resolve(self, mech: &Mechanism) -> Option<Resolved> {
        Some(match self {
            Self::Nodes(a, b) => {
                let ((ax, ay), (bx, by)) = (mech.node(a)?, mech.node(b)?);
                Resolved::Nodes([ax, ay], [bx, by])
            }
            Self::Angles(a, b) => Resolved::Angles(mech.angle(a)?, mech.angle(b)?),
        })
    }

    /// Value and derivatives in the state `(q, qd, qdd)`; `None` when a node or
    /// angle does not exist or a vector is too short.
    pub fn measure(self, mech: &Mechanism, q: &[f64], qd: &[f64], qdd: &[f64]) -> Option<Measure> {
        match self.resolve(mech)? {
            Resolved::Nodes(a, b) => {
                let diff = |x: &[f64]| -> Option<[f64; 2]> {
                    Some([
                        x.get(b[0].0)? - x.get(a[0].0)?,
                        x.get(b[1].0)? - x.get(a[1].0)?,
                    ])
                };
                let dot = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
                let (d, v, acc) = (diff(q)?, diff(qd)?, diff(qdd)?);
                let value = d[0].hypot(d[1]);
                if value < ZERO_LENGTH {
                    return Some(Measure {
                        value,
                        rate: 0.0,
                        accel: 0.0,
                    });
                }
                let rate = dot(d, v) / value;
                Some(Measure {
                    value,
                    rate,
                    accel: (dot(v, v) + dot(d, acc) - rate * rate) / value,
                })
            }
            Resolved::Angles(a, b) => {
                let diff = |x: &[f64]| Some(x.get(b.0)? - x.get(a.0)?);
                let start = mech.coords[b.0].value0 - mech.coords[a.0].value0;
                Some(Measure {
                    value: diff(q)? - start,
                    rate: diff(qd)?,
                    accel: diff(qdd)?,
                })
            }
        }
    }
}

enum Resolved {
    Nodes([CoordId; 2], [CoordId; 2]),
    Angles(CoordId, CoordId),
}

impl Connector {
    pub(crate) fn validate(&self, mech: &Mechanism) -> Result<(), ConnectorError> {
        let (Between::Nodes(a, b) | Between::Angles(a, b)) = self.between;
        if a == b {
            return Err(ConnectorError::SameEnds);
        }
        debug_assert!(self.between.resolve(mech).is_some(), "checked before");
        self.law.check(self.between)
    }

    /// Force in the state `(q, qd)`, see [`ConnectorLaw`] for its sign.
    pub fn force(&self, mech: &Mechanism, q: &[f64], qd: &[f64]) -> Option<f64> {
        let m = self.between.measure(mech, q, qd, qd)?;
        Some(self.law.force(m.value, m.rate))
    }

    /// Adds the forces on both ends to the generalized forces `out`.
    pub(crate) fn apply(&self, mech: &Mechanism, q: &[f64], qd: &[f64], out: &mut [f64]) {
        let (Some(force), Some(ends)) = (self.force(mech, q, qd), self.between.resolve(mech))
        else {
            return;
        };
        match ends {
            Resolved::Nodes(a, b) => {
                let d = [q[b[0].0] - q[a[0].0], q[b[1].0] - q[a[1].0]];
                let length = d[0].hypot(d[1]);
                if length < ZERO_LENGTH {
                    return;
                }
                for axis in 0..2 {
                    let f = force * d[axis] / length;
                    out[a[axis].0] += f;
                    out[b[axis].0] -= f;
                }
            }
            Resolved::Angles(a, b) => {
                out[a.0] += force;
                out[b.0] -= force;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    #[test]
    fn curve_interpolates_and_stays_constant_outside() {
        let c = Curve::new(vec![[1.0, 10.0], [2.0, 30.0], [4.0, 0.0]]).unwrap();
        for (x, y) in [(0.0, 10.0), (1.5, 20.0), (3.0, 15.0), (9.0, 0.0)] {
            assert_abs_diff_eq!(c.eval(x), y, epsilon = 1e-12);
        }
        assert_eq!(Curve::new(vec![[0.0, 3.0]]).unwrap().eval(7.0), 3.0);
        assert_eq!(Curve::new(vec![]), Err(CurveError::TooFewRows));
        assert_eq!(
            Curve::new(vec![[0.0, 1.0], [0.0, 2.0]]),
            Err(CurveError::BadRow { row: 2 })
        );
    }

    #[test]
    fn gas_spring_pushes_harder_when_compressed_and_fails_beyond_its_column() {
        let gas = ConnectorLaw::GasSpring {
            force: 100.0,
            length: 0.5,
            column: 0.4,
            exponent: 1.0,
        };
        assert_abs_diff_eq!(gas.force(0.5, 0.0), -100.0, epsilon = 1e-12);
        assert_abs_diff_eq!(gas.force(0.3, 0.0), -200.0, epsilon = 1e-9);
        assert!(gas.force(0.1, 0.0).is_nan());
    }

    #[test]
    fn friction_opposes_the_motion() {
        let friction = ConnectorLaw::Friction {
            force: 5.0,
            speed: 1e-3,
        };
        assert_abs_diff_eq!(friction.force(1.0, 0.1), 5.0, epsilon = 1e-12);
        assert_abs_diff_eq!(friction.force(1.0, -0.1), -5.0, epsilon = 1e-12);
        assert_eq!(friction.force(1.0, 0.0), 0.0);
    }
}
