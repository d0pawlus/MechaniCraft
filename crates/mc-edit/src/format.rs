//! The native `.mcraft` file: JSON with a format name, a version and a sketch.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::sketch::{EditError, Sketch};

const FORMAT: &str = "mechanicraft";
/// Increase on every change of [`Sketch`] that old versions cannot read. Older
/// files stay readable through defaults of new fields.
///
/// - 1: first version
/// - 2: motion laws
/// - 3: springs, dampers, friction, sensors and external torques
/// - 4: gears, belts and racks
/// - 5: tracks
/// - 6: optimization and formulas
const VERSION: u32 = 6;

/// Errors reading a `.mcraft` file.
#[derive(Debug, Error)]
pub enum FormatError {
    #[error("not a MechaniCraft project: {0}")]
    NotAProject(String),
    #[error(
        "made with a newer version of MechaniCraft (file version {found}, supported {VERSION})"
    )]
    TooNew { found: u32 },
    #[error("damaged project: {0}")]
    Damaged(serde_json::Error),
    #[error("inconsistent project: {0}")]
    Inconsistent(#[from] EditError),
}

/// The part of the file every version has.
#[derive(Deserialize)]
struct Header {
    format: String,
    version: u32,
}

#[derive(Serialize)]
struct FileRef<'a> {
    format: &'a str,
    version: u32,
    project: &'a Sketch,
}

#[derive(Deserialize)]
struct Body {
    project: Sketch,
}

/// Contents of a `.mcraft` file for `sketch`.
pub fn to_json(sketch: &Sketch) -> String {
    let file = FileRef {
        format: FORMAT,
        version: VERSION,
        project: sketch,
    };
    // Only maps with non-string keys or failing `Serialize` impls can fail.
    let mut text = serde_json::to_string_pretty(&file).expect("a sketch is plain data");
    text.push('\n');
    text
}

/// Reads and checks a `.mcraft` file. Unfinished mechanisms are accepted.
pub fn from_json(bytes: &[u8]) -> Result<Sketch, FormatError> {
    // The header goes first, so that a newer file is reported as such and not
    // as damaged.
    let header: Header =
        serde_json::from_slice(bytes).map_err(|e| FormatError::NotAProject(e.to_string()))?;
    if header.format != FORMAT {
        return Err(FormatError::NotAProject(format!(
            "unknown format {:?}",
            header.format
        )));
    }
    if header.version > VERSION {
        return Err(FormatError::TooNew {
            found: header.version,
        });
    }
    let body: Body = serde_json::from_slice(bytes).map_err(FormatError::Damaged)?;
    body.project.compile()?;
    Ok(body.project)
}
