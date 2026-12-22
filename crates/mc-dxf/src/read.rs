//! Reading the straight lines of a drawing.

use std::collections::BTreeMap;

use thiserror::Error;

use crate::EXTRA_LAYER;

/// How files start that hold the same data in binary form.
const BINARY: &[u8] = b"AutoCAD Binary DXF";

#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum DxfError {
    #[error("this is a binary DXF file: save it as ASCII DXF")]
    Binary,
    #[error("line {0}: a group code was expected")]
    BadCode(usize),
    #[error("line {0}: a number was expected")]
    BadNumber(usize),
    #[error("the file has no drawing in it")]
    NoEntities,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Line {
    /// Ends in metres.
    pub ends: [[f64; 2]; 2],
    pub layer: String,
}

/// What was found in a drawing.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Lines {
    pub lines: Vec<Line>,
    /// Kinds of other entities and how many there are.
    pub skipped: BTreeMap<String, usize>,
}

/// Whether `bytes` look like a DXF file, readable or not.
pub fn is_dxf(bytes: &[u8]) -> bool {
    if bytes.starts_with(BINARY) {
        return true;
    }
    // Comments may come before the first section.
    let head = String::from_utf8_lossy(&bytes[..bytes.len().min(4096)]);
    let mut lines = head.lines().map(str::trim);
    while let (Some(code), Some(value)) = (lines.next(), lines.next()) {
        match code.trim_start_matches('\u{feff}') {
            "999" => {}
            code => return code == "0" && value == "SECTION",
        }
    }
    false
}

/// A group code with its value and the line of the value.
#[derive(Clone, Copy)]
struct Pair<'a> {
    code: i32,
    value: &'a str,
    line: usize,
}

impl Pair<'_> {
    fn number(&self) -> Result<f64, DxfError> {
        let number = self.value.parse::<f64>().ok().filter(|v| v.is_finite());
        number.ok_or(DxfError::BadNumber(self.line))
    }

    /// Flags; anything else than a number counts as none.
    fn flags(&self) -> i64 {
        self.value.parse().unwrap_or(0)
    }
}

/// An entity: its name and the pairs that follow.
struct Raw<'a> {
    name: &'a str,
    pairs: &'a [Pair<'a>],
}

impl<'a> Raw<'a> {
    fn find(&self, code: i32) -> Option<&'a Pair<'a>> {
        self.pairs.iter().find(|p| p.code == code)
    }

    fn flags(&self, code: i32) -> i64 {
        self.find(code).map_or(0, Pair::flags)
    }

    fn layer(&self) -> &'a str {
        self.find(8).map_or("0", |p| p.value)
    }

    /// Coordinates `10 + i` and `20 + i`; a missing one is 0.
    fn point(&self, i: i32) -> Result<[f64; 2], DxfError> {
        let coordinate = |code| self.find(code).map_or(Ok(0.0), Pair::number);
        Ok([coordinate(10 + i)?, coordinate(20 + i)?])
    }

    /// Drawn on the back of the drawing plane, where x points the other way.
    fn is_mirrored(&self) -> Result<bool, DxfError> {
        Ok(self.find(230).map_or(Ok(1.0), Pair::number)? < 0.0)
    }
}

/// Reads the lines and polylines of the model. Curved parts of polylines and
/// all other entities are counted as skipped.
pub fn read(bytes: &[u8]) -> Result<Lines, DxfError> {
    if bytes.starts_with(BINARY) {
        return Err(DxfError::Binary);
    }
    let text = String::from_utf8_lossy(bytes);
    let pairs = pairs(text.trim_start_matches('\u{feff}'))?;
    let entities = section(&pairs, "ENTITIES").ok_or(DxfError::NoEntities)?;
    let unit = unit(section(&pairs, "HEADER").unwrap_or_default());

    let mut found = Lines::default();
    let mut entities = split(entities).into_iter().peekable();
    while let Some(entity) = entities.next() {
        // The vertices of an old polyline are entities of their own.
        let mut vertices = Vec::new();
        if entity.name == "POLYLINE" {
            while let Some(vertex) = entities.next_if(|e| e.name == "VERTEX") {
                vertices.push(vertex);
            }
            entities.next_if(|e| e.name == "SEQEND");
        }
        let layer = entity.layer();
        // 67 marks what belongs to a printed page and not to the model.
        if entity.flags(67) != 0 || layer.to_uppercase().starts_with(EXTRA_LAYER) {
            continue;
        }
        let mut skip = |what: &str| *found.skipped.entry(what.to_owned()).or_default() += 1;
        let (points, closed) = match entity.name {
            "LINE" => {
                let ends = [entity.point(0)?, entity.point(1)?];
                (ends.map(|p| (p, false)).to_vec(), false)
            }
            "LWPOLYLINE" => (light_vertices(&entity)?, entity.flags(70) & 1 != 0),
            // Flags 16 and 64 are surfaces.
            "POLYLINE" if entity.flags(70) & (16 | 64) == 0 => {
                (old_vertices(&entity, &vertices)?, entity.flags(70) & 1 != 0)
            }
            other => {
                skip(other);
                continue;
            }
        };
        let next = points
            .iter()
            .skip(1)
            .chain(points.first().filter(|_| closed));
        for (&(p, curved), &(q, _)) in points.iter().zip(next) {
            if curved {
                skip("curved polyline part");
                continue;
            }
            found.lines.push(Line {
                ends: [p, q].map(|p| p.map(|v| v * unit)),
                layer: layer.to_owned(),
            });
        }
    }
    Ok(found)
}

fn pairs(text: &str) -> Result<Vec<Pair<'_>>, DxfError> {
    let mut lines = text.lines().map(str::trim).enumerate();
    let mut pairs = Vec::new();
    while let Some((i, code)) = lines.next() {
        let Some((k, value)) = lines.next() else {
            // An empty line at the end is not a pair.
            return if code.is_empty() {
                Ok(pairs)
            } else {
                Err(DxfError::BadCode(i + 1))
            };
        };
        pairs.push(Pair {
            code: code.parse().map_err(|_| DxfError::BadCode(i + 1))?,
            value,
            line: k + 1,
        });
        if code == "0" && value == "EOF" {
            break;
        }
    }
    Ok(pairs)
}

/// Pairs between the name of a section and its end.
fn section<'a>(pairs: &'a [Pair<'a>], name: &str) -> Option<&'a [Pair<'a>]> {
    let start = pairs.windows(2).position(|w| {
        (w[0].code, w[0].value) == (0, "SECTION") && (w[1].code, w[1].value) == (2, name)
    })?;
    let rest = &pairs[start + 2..];
    let end = rest
        .iter()
        .position(|p| p.code == 0 && matches!(p.value, "ENDSEC" | "EOF"));
    Some(&rest[..end.unwrap_or(rest.len())])
}

fn split<'a>(pairs: &'a [Pair<'a>]) -> Vec<Raw<'a>> {
    let starts: Vec<usize> = (0..pairs.len()).filter(|&i| pairs[i].code == 0).collect();
    let ends = starts.iter().skip(1).copied().chain([pairs.len()]);
    let ranges = starts.iter().zip(ends);
    ranges
        .map(|(&start, end)| Raw {
            name: pairs[start].value,
            pairs: &pairs[start + 1..end],
        })
        .collect()
}

/// Metres in the unit of the drawing; millimetres when it does not say.
fn unit(header: &[Pair]) -> f64 {
    let name = header
        .iter()
        .position(|p| p.code == 9 && p.value == "$INSUNITS");
    let value = name.and_then(|i| header.get(i + 1)).map_or(0, Pair::flags);
    match value {
        1 => 0.0254,
        2 => 0.3048,
        5 => 1e-2,
        6 => 1.0,
        7 => 1e3,
        10 => 0.9144,
        13 => 1e-6,
        14 => 0.1,
        _ => 1e-3,
    }
}

/// Points, each with whether the part that follows is curved.
type Vertices = Vec<([f64; 2], bool)>;

fn light_vertices(entity: &Raw) -> Result<Vertices, DxfError> {
    let side = if entity.is_mirrored()? { -1.0 } else { 1.0 };
    let mut vertices: Vertices = Vec::new();
    for pair in entity.pairs {
        match (pair.code, vertices.last_mut()) {
            (10, _) => vertices.push(([side * pair.number()?, 0.0], false)),
            (20, Some((p, _))) => p[1] = pair.number()?,
            (42, Some((_, curved))) => *curved = pair.number()? != 0.0,
            _ => {}
        }
    }
    Ok(vertices)
}

fn old_vertices(entity: &Raw, vertices: &[Raw]) -> Result<Vertices, DxfError> {
    let side = if entity.is_mirrored()? { -1.0 } else { 1.0 };
    // Flag 16 is a control point of a spline, which is not on the line.
    let drawn = vertices.iter().filter(|v| v.flags(70) & 16 == 0);
    drawn
        .map(|v| {
            let [x, y] = v.point(0)?;
            let curved = v.find(42).map_or(Ok(0.0), Pair::number)? != 0.0;
            Ok(([side * x, y], curved))
        })
        .collect()
}
