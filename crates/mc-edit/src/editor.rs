//! Undo history around a [`Sketch`].

use crate::sketch::{EditError, Sketch};

/// Oldest steps are dropped beyond this number.
const MAX_UNDO: usize = 200;

/// Identifies a continuous edit, e.g. dragging one node: `(what, number)`.
pub type MergeKey = (&'static str, u32);

/// A sketch with undo and redo.
///
/// Every edit is checked with [`Sketch::compile`] and rejected as a whole when
/// it would make the sketch contradictory.
#[derive(Debug, Clone, Default)]
pub struct Editor {
    sketch: Sketch,
    undo: Vec<Sketch>,
    redo: Vec<Sketch>,
    saved: Sketch,
    merging: Option<MergeKey>,
    revision: u64,
}

impl Editor {
    /// Editor for a sketch that is already on disk (or empty). Fails when the
    /// sketch is contradictory.
    pub fn new(sketch: Sketch) -> Result<Self, EditError> {
        sketch.compile()?;
        Ok(Self {
            saved: sketch.clone(),
            sketch,
            ..Self::default()
        })
    }

    pub fn sketch(&self) -> &Sketch {
        &self.sketch
    }

    /// Changes whenever the sketch changes, for caching derived data.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// Applies an edit as one undo step. On error nothing changes.
    pub fn apply<T>(
        &mut self,
        edit: impl FnOnce(&mut Sketch) -> Result<T, EditError>,
    ) -> Result<T, EditError> {
        self.merging = None;
        self.run(edit, true)
    }

    /// Applies one of a series of edits. Consecutive edits with the same `key`
    /// form one undo step until [`Editor::end_merge`].
    pub fn apply_merged<T>(
        &mut self,
        key: MergeKey,
        edit: impl FnOnce(&mut Sketch) -> Result<T, EditError>,
    ) -> Result<T, EditError> {
        let first = self.merging != Some(key);
        let before = self.revision;
        let result = self.run(edit, first);
        if self.revision != before {
            self.merging = Some(key);
        }
        result
    }

    /// Ends a series of merged edits, e.g. when the pointer is released.
    pub fn end_merge(&mut self) {
        self.merging = None;
    }

    fn run<T>(
        &mut self,
        edit: impl FnOnce(&mut Sketch) -> Result<T, EditError>,
        new_step: bool,
    ) -> Result<T, EditError> {
        let mut next = self.sketch.clone();
        let value = edit(&mut next)?;
        next.compile()?;
        if next != self.sketch {
            let previous = std::mem::replace(&mut self.sketch, next);
            if new_step {
                self.undo.push(previous);
                if self.undo.len() > MAX_UNDO {
                    self.undo.remove(0);
                }
            }
            self.redo.clear();
            self.revision += 1;
        }
        Ok(value)
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// Takes back the last step; does nothing without one.
    pub fn undo(&mut self) {
        if let Some(previous) = self.undo.pop() {
            self.redo
                .push(std::mem::replace(&mut self.sketch, previous));
            self.merging = None;
            self.revision += 1;
        }
    }

    /// Repeats the last undone step; does nothing without one.
    pub fn redo(&mut self) {
        if let Some(next) = self.redo.pop() {
            self.undo.push(std::mem::replace(&mut self.sketch, next));
            self.merging = None;
            self.revision += 1;
        }
    }

    /// Whether the sketch differs from the one last saved or opened.
    pub fn is_dirty(&self) -> bool {
        self.sketch != self.saved
    }

    /// Records `written` as the state on disk. It is passed in, because the
    /// sketch may have changed while the file was being written.
    pub fn mark_saved(&mut self, written: Sketch) {
        self.saved = written;
    }
}
