//! Getting projects in and out: dialogs, drag and drop, saving.
//!
//! In the browser reading is asynchronous, so everything arrives through the
//! [`Inbox`], also on the desktop.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use eframe::egui;
use mc_edit::{Sketch, to_json};

/// Extension of native project files.
const EXTENSION: &str = "mcraft";

/// Outcome of a file operation.
#[derive(Debug, Clone, PartialEq)]
pub enum FileEvent {
    /// A file was read. `path` is `None` in the browser.
    Opened {
        name: String,
        bytes: Vec<u8>,
        path: Option<PathBuf>,
    },
    /// `sketch` was written.
    Saved {
        name: String,
        path: Option<PathBuf>,
        sketch: Box<Sketch>,
    },
    Failed(String),
}

/// File events waiting to be handled by the app.
#[derive(Debug, Clone, Default)]
pub struct Inbox(Arc<Mutex<Vec<FileEvent>>>);

impl Inbox {
    fn lock(&self) -> MutexGuard<'_, Vec<FileEvent>> {
        // A panic while pushing cannot leave the vector inconsistent.
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub fn push(&self, item: FileEvent) {
        self.lock().push(item);
    }

    /// Removes and returns everything received so far.
    pub fn take(&self) -> Vec<FileEvent> {
        std::mem::take(&mut *self.lock())
    }
}

/// Whether `path` is a native project that may be saved over.
pub fn is_native(path: &Path) -> bool {
    path.extension()
        .is_some_and(|e| e.eq_ignore_ascii_case(EXTENSION))
}

/// Suggested file name for a project shown as `name`.
pub fn suggested_name(name: &str) -> String {
    let stem = Path::new(name).file_stem().map_or_else(
        || "mechanism".to_owned(),
        |s| s.to_string_lossy().into_owned(),
    );
    format!("{stem}.{EXTENSION}")
}

/// Name and extensions of the open-dialog filter.
const OPEN_FILTER: &str = "MechaniCraft or SAM project";
const OPEN_EXT: [&str; 4] = [EXTENSION, "sam", "SAM", "Sam"];

/// Shows the open-file dialog; the chosen file arrives in `inbox`.
#[cfg(not(target_arch = "wasm32"))]
pub fn pick_file(inbox: &Inbox, _ctx: &egui::Context) {
    let Some(path) = rfd::FileDialog::new()
        .add_filter(OPEN_FILTER, &OPEN_EXT)
        .pick_file()
    else {
        return;
    };
    inbox.push(read_path(&path));
}

#[cfg(not(target_arch = "wasm32"))]
fn read_path(path: &Path) -> FileEvent {
    opened(path, std::fs::read(path).map_err(|e| e.to_string()))
}

/// Shows the open-file dialog; the chosen file arrives in `inbox`.
#[cfg(target_arch = "wasm32")]
pub fn pick_file(inbox: &Inbox, ctx: &egui::Context) {
    let dialog = rfd::AsyncFileDialog::new().add_filter(OPEN_FILTER, &OPEN_EXT);
    let inbox = inbox.clone();
    let ctx = ctx.clone();
    wasm_bindgen_futures::spawn_local(async move {
        if let Some(file) = dialog.pick_file().await {
            inbox.push(opened(Path::new(&file.file_name()), Ok(file.read().await)));
            ctx.request_repaint();
        }
    });
}

/// Writes `sketch` to `target`, or to a file chosen in a dialog. Nothing
/// arrives in `inbox` when the dialog is cancelled.
#[cfg(not(target_arch = "wasm32"))]
pub fn save(inbox: &Inbox, target: Option<&Path>, name: &str, sketch: &Sketch) {
    let event = match target {
        Some(path) => write_project(path, sketch),
        None => {
            let Some(path) = rfd::FileDialog::new()
                .add_filter("MechaniCraft project", &[EXTENSION])
                .set_file_name(suggested_name(name))
                .save_file()
            else {
                return;
            };
            write_chosen(&path, sketch)
        }
    };
    inbox.push(event);
}

/// Downloads `sketch` as a file.
#[cfg(target_arch = "wasm32")]
pub fn save(inbox: &Inbox, _target: Option<&Path>, name: &str, sketch: &Sketch) {
    let name = suggested_name(name);
    inbox.push(match crate::web::download(&name, &to_json(sketch)) {
        Ok(()) => FileEvent::Saved {
            name,
            path: None,
            sketch: Box::new(sketch.clone()),
        },
        Err(err) => FileEvent::Failed(err),
    });
}

/// Writes to a path from the save dialog. Another extension gets `.mcraft`
/// appended, so that a `.SAM` file is never replaced. The dialog has not asked
/// about the resulting name, so an existing file is left alone.
#[cfg(not(target_arch = "wasm32"))]
fn write_chosen(path: &Path, sketch: &Sketch) -> FileEvent {
    if is_native(path) {
        return write_project(path, sketch);
    }
    let mut full = path.as_os_str().to_owned();
    full.push(".");
    full.push(EXTENSION);
    let full = PathBuf::from(full);
    if full.exists() {
        return FileEvent::Failed(format!(
            "{} already exists, choose another name",
            display_name(&full)
        ));
    }
    write_project(&full, sketch)
}

#[cfg(not(target_arch = "wasm32"))]
fn write_project(path: &Path, sketch: &Sketch) -> FileEvent {
    let name = display_name(path);
    match replace_file(path, &to_json(sketch)) {
        Ok(()) => FileEvent::Saved {
            name,
            path: Some(path.to_owned()),
            sketch: Box::new(sketch.clone()),
        },
        Err(err) => FileEvent::Failed(format!("{name}: not saved: {err}")),
    }
}

/// Writes beside `path` and then renames, so that a failed write (e.g. on a
/// full disk) leaves the previous version intact.
#[cfg(not(target_arch = "wasm32"))]
fn replace_file(path: &Path, text: &str) -> std::io::Result<()> {
    // Keep a symbolic link and replace the file it points to.
    let path = std::fs::canonicalize(path).unwrap_or_else(|_| path.to_owned());
    let mut temp = path.as_os_str().to_owned();
    temp.push(format!(".{}.tmp", std::process::id()));
    let temp = PathBuf::from(temp);
    let result = std::fs::write(&temp, text).and_then(|()| std::fs::rename(&temp, &path));
    if result.is_err() {
        // Best effort: the original error is the one worth reporting.
        let _ = std::fs::remove_file(&temp);
    }
    result
}

/// Reads files dropped on the window into `inbox`.
#[cfg(not(target_arch = "wasm32"))]
pub fn receive_dropped(inbox: &Inbox, _ctx: &egui::Context, files: Vec<egui::DroppedFileHandle>) {
    for file in files {
        inbox.push(opened(file.path(), file.bytes()));
    }
}

/// Reads files dropped on the page into `inbox`.
#[cfg(target_arch = "wasm32")]
pub fn receive_dropped(inbox: &Inbox, ctx: &egui::Context, files: Vec<egui::DroppedFileHandle>) {
    for file in files {
        let inbox = inbox.clone();
        let ctx = ctx.clone();
        wasm_bindgen_futures::spawn_local(async move {
            let bytes = file.bytes_async().await;
            inbox.push(opened(file.path(), bytes));
            ctx.request_repaint();
        });
    }
}

fn opened(path: &Path, bytes: Result<Vec<u8>, String>) -> FileEvent {
    let name = display_name(path);
    match bytes {
        Ok(bytes) => FileEvent::Opened {
            name,
            bytes,
            // Browsers only give a file name, which cannot be written to.
            path: cfg!(not(target_arch = "wasm32")).then(|| path.to_owned()),
        },
        Err(err) => FileEvent::Failed(format!("{name}: {err}")),
    }
}

/// File name of `path`, or the whole path when it has none.
fn display_name(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    )
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;

    /// Empty directory that is removed at the end of the test.
    struct TempDir(PathBuf);

    impl TempDir {
        fn new(name: &str) -> Self {
            let dir =
                std::env::temp_dir().join(format!("mcraft-test-{}-{name}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(&dir).unwrap();
            Self(dir)
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn inbox_take_drains_in_order() {
        let inbox = Inbox::default();
        inbox.push(FileEvent::Failed("a".into()));
        inbox.clone().push(FileEvent::Failed("b".into()));
        assert_eq!(
            inbox.take(),
            [FileEvent::Failed("a".into()), FileEvent::Failed("b".into())]
        );
        assert!(inbox.take().is_empty());
    }

    #[test]
    fn read_path_reports_missing_file_with_its_name() {
        let event = read_path(Path::new("/definitely/missing/x.sam"));
        assert!(
            matches!(&event, FileEvent::Failed(e) if e.starts_with("x.sam: ")),
            "{event:?}"
        );
    }

    #[test]
    fn saving_never_replaces_a_file_of_another_type() {
        let dir = TempDir::new("chosen");
        let sam = dir.0.join("a.sam");
        std::fs::write(&sam, "SAMASCII").unwrap();
        let sketch = Sketch::default();

        let event = write_chosen(&sam, &sketch);
        assert!(matches!(&event, FileEvent::Saved { name, .. } if name == "a.sam.mcraft"));
        assert_eq!(std::fs::read_to_string(&sam).unwrap(), "SAMASCII");
        // The appended name was not confirmed in the dialog.
        assert!(matches!(write_chosen(&sam, &sketch), FileEvent::Failed(_)));
        // A native name was, so it is written over.
        let native = dir.0.join("a.sam.mcraft");
        assert!(matches!(
            write_chosen(&native, &sketch),
            FileEvent::Saved { .. }
        ));
    }

    #[test]
    fn failed_write_is_reported() {
        let event = write_project(
            Path::new("/definitely/missing/x.mcraft"),
            &Sketch::default(),
        );
        assert!(matches!(&event, FileEvent::Failed(e) if e.starts_with("x.mcraft: not saved")));
    }

    #[test]
    fn saving_over_a_file_leaves_no_temporary_file() {
        let dir = TempDir::new("replace");
        let path = dir.0.join("a.mcraft");
        std::fs::write(&path, "old").unwrap();
        let event = write_project(&path, &Sketch::default());
        assert!(matches!(event, FileEvent::Saved { .. }));
        assert_eq!(
            std::fs::read_to_string(&path).unwrap(),
            to_json(&Sketch::default())
        );
        assert_eq!(std::fs::read_dir(&dir.0).unwrap().count(), 1);
    }

    #[test]
    fn suggested_name_replaces_the_extension() {
        assert_eq!(suggested_name("SLCR.SAM"), "SLCR.mcraft");
        assert_eq!(suggested_name("Untitled"), "Untitled.mcraft");
    }
}
