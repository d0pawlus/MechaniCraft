//! Writing a drawing in the format of release 12, which every program reads.

use std::collections::BTreeSet;
use std::fmt::{Display, Write};

/// Millimetres in a metre.
const SCALE: f64 = 1e3;

#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    Point([f64; 2]),
    Line([[f64; 2]; 2]),
    Circle { center: [f64; 2], radius: f64 },
    Polyline(Vec<[f64; 2]>),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Entity {
    /// Upper case letters, digits and `_` are safe in every program.
    pub layer: String,
    pub shape: Shape,
}

struct Out(String);

impl Out {
    fn pair(&mut self, code: i32, value: impl Display) {
        // Writing to a string cannot fail.
        let _ = write!(self.0, "{code}\n{value}\n");
    }

    /// Coordinates `10 + i`, `20 + i` and height 0.
    fn point(&mut self, i: i32, p: [f64; 2]) {
        for (code, v) in [(10, p[0]), (20, p[1]), (30, 0.0)] {
            self.pair(code + i, format_args!("{:.6}", v * SCALE));
        }
    }
}

/// Drawing with `entities`. Those with a number that is not finite are left
/// out, because they would make the file unreadable.
pub fn write(entities: &[Entity]) -> String {
    let mut out = Out(String::new());
    out.pair(999, "MechaniCraft, units: millimetres");
    out.pair(0, "SECTION");
    out.pair(2, "HEADER");
    out.pair(9, "$ACADVER");
    out.pair(1, "AC1009");
    out.pair(0, "ENDSEC");

    out.pair(0, "SECTION");
    out.pair(2, "TABLES");
    out.pair(0, "TABLE");
    out.pair(2, "LTYPE");
    out.pair(70, 1);
    out.pair(0, "LTYPE");
    out.pair(2, "CONTINUOUS");
    out.pair(70, 0);
    out.pair(3, "Solid line");
    out.pair(72, 65);
    out.pair(73, 0);
    out.pair(40, "0.0");
    out.pair(0, "ENDTAB");
    let layers: BTreeSet<&str> = entities.iter().map(|e| e.layer.as_str()).collect();
    out.pair(0, "TABLE");
    out.pair(2, "LAYER");
    out.pair(70, layers.len());
    for (i, layer) in layers.iter().enumerate() {
        out.pair(0, "LAYER");
        out.pair(2, layer);
        out.pair(70, 0);
        // The first seven colors have names; 7 is black or white.
        out.pair(62, 7 - i % 7);
        out.pair(6, "CONTINUOUS");
    }
    out.pair(0, "ENDTAB");
    out.pair(0, "ENDSEC");

    out.pair(0, "SECTION");
    out.pair(2, "ENTITIES");
    for entity in entities.iter().filter(|e| e.shape.is_finite()) {
        entity.write(&mut out);
    }
    out.pair(0, "ENDSEC");
    out.pair(0, "EOF");
    out.0
}

impl Shape {
    fn is_finite(&self) -> bool {
        let finite = |points: &[[f64; 2]]| points.iter().flatten().all(|v| v.is_finite());
        match self {
            Self::Point(p) => finite(&[*p]),
            Self::Line(ends) => finite(ends),
            Self::Circle { center, radius } => finite(&[*center]) && radius.is_finite(),
            Self::Polyline(points) => finite(points),
        }
    }
}

impl Entity {
    fn write(&self, out: &mut Out) {
        let mut start = |name: &str| {
            out.pair(0, name);
            out.pair(8, &self.layer);
        };
        match &self.shape {
            Shape::Point(p) => {
                start("POINT");
                out.point(0, *p);
            }
            Shape::Line([p, q]) => {
                start("LINE");
                out.point(0, *p);
                out.point(1, *q);
            }
            Shape::Circle { center, radius } => {
                start("CIRCLE");
                out.point(0, *center);
                out.pair(40, format_args!("{:.6}", radius * SCALE));
            }
            Shape::Polyline(points) => {
                start("POLYLINE");
                // Vertices follow.
                out.pair(66, 1);
                out.point(0, [0.0, 0.0]);
                for p in points {
                    out.pair(0, "VERTEX");
                    out.pair(8, &self.layer);
                    out.point(0, *p);
                }
                out.pair(0, "SEQEND");
                out.pair(8, &self.layer);
            }
        }
    }
}
