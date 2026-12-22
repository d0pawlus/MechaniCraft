//! A linkage that relates two angles.

use mc_edit::Step;

use crate::four_bar::{FourBar, STEPS};
use crate::positions::{at_part_ends, in_two_parts, turns};
use crate::vector::{add, direction, polar};
use crate::{Design, SynthError};

/// Angle error in radians that is rounding.
const REACHED: f64 = 1e-6;

/// Four-bar linkage with supports `ground` apart whose output link has the
/// second angle of every pair when the crank has the first. Angles are measured
/// from the line between the supports.
///
/// Solves Freudenstein's equation
/// `K1 cos(out) - K2 cos(in) + K3 = cos(in - out)`.
pub fn angle_function(ground: f64, pairs: [[f64; 2]; 3]) -> Result<Design, SynthError> {
    if !ground.is_finite() || pairs.iter().flatten().any(|v| !v.is_finite()) {
        return Err(SynthError::NotFinite);
    }
    if ground <= 0.0 {
        return Err(SynthError::BadLength);
    }
    let rows = pairs.map(|[input, output]| [output.cos(), -input.cos(), 1.0]);
    let right = pairs.map(|[input, output]| (input - output).cos());
    let [k1, k2, k3] = solve(rows, right).ok_or(SynthError::NoFunction)?;
    // Negative lengths are links that point the other way.
    let (crank, rocker) = (ground / k1, ground / k2);
    let coupler2 = crank * crank + rocker * rocker + ground * ground - 2.0 * crank * rocker * k3;
    let longest = 1e4 * ground;
    let possible = |l: f64| l.is_finite() && l.abs() < longest && l.abs() * 1e4 > ground;
    if !(possible(crank) && possible(rocker) && coupler2 > 0.0 && possible(coupler2.sqrt())) {
        return Err(SynthError::NoFunction);
    }
    let b0 = [ground, 0.0];
    let linkage = FourBar {
        a0: [0.0, 0.0],
        a: polar(crank, pairs[0][0]),
        b: add(b0, polar(rocker, pairs[0][1])),
        b0,
        tracer: None,
    };
    let turns = turns(pairs.map(|p| p[0]));
    if turns[0] == 0.0 || turns[0] == turns[1] {
        return Err(SynthError::NoFunction);
    }

    let l = linkage.lengths();
    let mut notes = vec![format!(
        "Crank {:.4} m, coupler {:.4} m, output link {:.4} m.",
        l.crank, l.coupler, l.rocker
    )];
    let reached = at_part_ends(&linkage.sketch(&in_two_parts(turns))?, [3, 4]);
    let start = direction(b0, linkage.b);
    for (i, pair) in pairs.iter().enumerate().skip(1) {
        let wanted = pair[1] - pairs[0][1];
        let error = reached.map(|r| {
            let turned = direction(r[i - 1][1], r[i - 1][0]) - start;
            // Whole turns do not matter.
            (turned - wanted).sin().hypot((turned - wanted).cos() - 1.0)
        });
        if error.is_none_or(|e| e > REACHED) {
            notes.push(format!(
                "Pair {} is not reached: the linkage would have to be taken apart in between.",
                i + 1
            ));
        }
    }
    Ok(Design {
        sketch: linkage.sketch(&[Step::linear(1.0, STEPS, turns[1])])?,
        traced: Some(3),
        notes,
    })
}

/// Solution of three linear equations by Cramer's rule.
fn solve(m: [[f64; 3]; 3], r: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(m);
    if d.abs() < 1e-12 {
        return None;
    }
    let column = |k: usize| {
        let mut n = m;
        for (row, value) in n.iter_mut().zip(r) {
            row[k] = value;
        }
        det(n) / d
    };
    Some([column(0), column(1), column(2)])
}
