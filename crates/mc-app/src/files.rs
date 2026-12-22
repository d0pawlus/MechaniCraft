//! Getting projects in and out: dialogs, drag and drop, saving.
//!
//! Dialogs and browser files are asynchronous, so everything arrives through
//! the [`Inbox`].

#[cfg(not(target_arch = "wasm32"))]
use std::io::{ErrorKind, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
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
    /// A file was read for something inside the project.
    Loaded {
        what: Wanted,
        name: String,
        bytes: Vec<u8>,
    },
    /// Results were written to a file of this name.
    Exported(String),
    Failed(String),
}

/// Files that are only written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Export {
    /// Table of all channels.
    Csv,
    /// Drawing of the current frame.
    Dxf,
}

impl Export {
    fn extension(self) -> &'static str {
        match self {
            Self::Csv => "csv",
            Self::Dxf => "dxf",
        }
    }
}

/// What a chosen file is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wanted {
    Project,
    /// Motion of part `part` of the drive on `element`.
    Motion {
        element: u32,
        part: usize,
    },
}

/// File events waiting to be handled by the app.
#[derive(Debug, Clone, Default)]
pub struct Inbox {
    events: Arc<Mutex<Vec<FileEvent>>>,
    /// A dialog is open; a second one would only hide behind it.
    dialog: Arc<AtomicBool>,
}

impl Inbox {
    fn lock(&self) -> MutexGuard<'_, Vec<FileEvent>> {
        // A panic while pushing cannot leave the vector inconsistent.
        self.events.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub fn push(&self, item: FileEvent) {
        self.lock().push(item);
    }

    /// Claims the only dialog slot; `false` when a dialog is open already.
    fn open_dialog(&self) -> bool {
        !self.dialog.swap(true, Ordering::Relaxed)
    }

    #[cfg(test)]
    pub fn pretend_waiting(&self, waiting: bool) {
        self.dialog.store(waiting, Ordering::Relaxed);
    }

    /// Whether a dialog is open.
    pub fn is_waiting(&self) -> bool {
        self.dialog.load(Ordering::Relaxed)
    }

    /// Ends the dialog, with what came out of it.
    fn close_dialog(&self, event: Option<FileEvent>, ctx: &egui::Context) {
        self.dialog.store(false, Ordering::Relaxed);
        if let Some(event) = event {
            self.push(event);
        }
        ctx.request_repaint();
    }

    /// Removes and returns everything received so far.
    pub fn take(&self) -> Vec<FileEvent> {
        std::mem::take(&mut *self.lock())
    }
}

/// Whether `path` is a native project that may be saved over.
pub fn is_native(path: &Path) -> bool {
    has_extension(path, EXTENSION)
}

fn has_extension(path: &Path, extension: &str) -> bool {
    path.extension()
        .is_some_and(|e| e.eq_ignore_ascii_case(extension))
}

/// Suggested file name for a project shown as `name`.
pub fn suggested_name(name: &str, extension: &str) -> String {
    let stem = Path::new(name).file_stem().map_or_else(
        || "mechanism".to_owned(),
        |s| s.to_string_lossy().into_owned(),
    );
    format!("{stem}.{extension}")
}

impl Wanted {
    /// Dialog with the file types that fit.
    fn dialog(self) -> rfd::AsyncFileDialog {
        let dialog = rfd::AsyncFileDialog::new();
        match self {
            Self::Project => dialog.add_filter(
                "MechaniCraft or SAM project, DXF drawing",
                &[EXTENSION, "sam", "SAM", "Sam", "dxf", "DXF"],
            ),
            // Motion files come with any extension.
            Self::Motion { .. } => dialog,
        }
    }
}

/// Runs a dialog without blocking the window.
#[cfg(not(target_arch = "wasm32"))]
fn run_dialog(work: impl Future<Output = ()> + Send + 'static) {
    std::thread::spawn(move || pollster::block_on(work));
}

/// Runs a dialog without blocking the page.
#[cfg(target_arch = "wasm32")]
fn run_dialog(work: impl Future<Output = ()> + 'static) {
    wasm_bindgen_futures::spawn_local(work);
}

/// Shows the open-file dialog; the chosen file arrives in `inbox`.
pub fn pick_file(inbox: &Inbox, ctx: &egui::Context, what: Wanted) {
    if !inbox.open_dialog() {
        return;
    }
    let (inbox, ctx) = (inbox.clone(), ctx.clone());
    // Created here: macOS wants its dialogs on the main thread.
    let chosen = what.dialog().pick_file();
    run_dialog(async move {
        let event = match chosen.await {
            Some(file) => Some(read_chosen(&file, what).await),
            None => None,
        };
        inbox.close_dialog(event, &ctx);
    });
}

#[cfg(not(target_arch = "wasm32"))]
async fn read_chosen(file: &rfd::FileHandle, what: Wanted) -> FileEvent {
    read_path(file.path(), what)
}

#[cfg(target_arch = "wasm32")]
async fn read_chosen(file: &rfd::FileHandle, what: Wanted) -> FileEvent {
    opened(Path::new(&file.file_name()), Ok(file.read().await), what)
}

#[cfg(not(target_arch = "wasm32"))]
fn read_path(path: &Path, what: Wanted) -> FileEvent {
    opened(path, std::fs::read(path).map_err(|e| e.to_string()), what)
}

/// Writes `sketch` to `target`, or to a file chosen in a dialog. Nothing
/// arrives in `inbox` when the dialog is cancelled.
#[cfg(not(target_arch = "wasm32"))]
pub fn save(
    inbox: &Inbox,
    ctx: &egui::Context,
    target: Option<&Path>,
    name: &str,
    sketch: &Sketch,
) {
    if let Some(path) = target {
        inbox.push(write_project(path, sketch));
        return;
    }
    if !inbox.open_dialog() {
        return;
    }
    let (inbox, ctx, sketch) = (inbox.clone(), ctx.clone(), sketch.clone());
    let chosen = rfd::AsyncFileDialog::new()
        .add_filter("MechaniCraft project", &[EXTENSION])
        .set_file_name(suggested_name(name, EXTENSION))
        .save_file();
    run_dialog(async move {
        let event = chosen.await.map(|f| write_chosen(f.path(), &sketch));
        inbox.close_dialog(event, &ctx);
    });
}

/// Downloads `sketch` as a file.
#[cfg(target_arch = "wasm32")]
pub fn save(
    inbox: &Inbox,
    _ctx: &egui::Context,
    _target: Option<&Path>,
    name: &str,
    sketch: &Sketch,
) {
    let name = suggested_name(name, EXTENSION);
    inbox.push(match crate::web::download(&name, &to_json(sketch)) {
        Ok(()) => FileEvent::Saved {
            name,
            path: None,
            sketch: Box::new(sketch.clone()),
        },
        Err(err) => FileEvent::Failed(err),
    });
}

/// Writes results to a file chosen in a dialog.
#[cfg(not(target_arch = "wasm32"))]
pub fn export(inbox: &Inbox, ctx: &egui::Context, name: &str, kind: Export, text: String) {
    if !inbox.open_dialog() {
        return;
    }
    let (inbox, ctx) = (inbox.clone(), ctx.clone());
    let extension = kind.extension();
    let chosen = rfd::AsyncFileDialog::new()
        .add_filter(extension.to_uppercase(), &[extension])
        .set_file_name(suggested_name(name, extension))
        .save_file();
    run_dialog(async move {
        let event = chosen.await.map(|f| write_export(f.path(), kind, &text));
        inbox.close_dialog(event, &ctx);
    });
}

/// Downloads results as a file.
#[cfg(target_arch = "wasm32")]
pub fn export(inbox: &Inbox, _ctx: &egui::Context, name: &str, kind: Export, text: String) {
    let name = suggested_name(name, kind.extension());
    inbox.push(match crate::web::download(&name, &text) {
        Ok(()) => FileEvent::Exported(name),
        Err(err) => FileEvent::Failed(err),
    });
}

#[cfg(not(target_arch = "wasm32"))]
fn write_export(path: &Path, kind: Export, text: &str) -> FileEvent {
    let written = with_extension(path, kind.extension()).and_then(|path| {
        let name = display_name(&path);
        match replace_file(&path, text) {
            Ok(()) => Ok(name),
            Err(err) => Err(format!("{name}: not saved: {err}")),
        }
    });
    written.map_or_else(FileEvent::Failed, FileEvent::Exported)
}

#[cfg(not(target_arch = "wasm32"))]
fn write_chosen(path: &Path, sketch: &Sketch) -> FileEvent {
    match with_extension(path, EXTENSION) {
        Ok(path) => write_project(&path, sketch),
        Err(err) => FileEvent::Failed(err),
    }
}

/// Path from a save dialog with `extension`. Another extension is kept and
/// gets this one appended, so that e.g. a `.SAM` file is never replaced. The
/// dialog has not asked about the resulting name, so it must be a new one.
#[cfg(not(target_arch = "wasm32"))]
fn with_extension(path: &Path, extension: &str) -> Result<PathBuf, String> {
    if has_extension(path, extension) {
        return Ok(path.to_owned());
    }
    let mut full = path.as_os_str().to_owned();
    full.push(".");
    full.push(extension);
    let full = PathBuf::from(full);
    if full.exists() {
        return Err(format!(
            "{} already exists, choose another name",
            display_name(&full)
        ));
    }
    Ok(full)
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
    let (mut file, temp) = create_beside(&path)?;
    let written = file.write_all(text.as_bytes());
    drop(file); // Windows does not rename an open file.
    let result = written.and_then(|()| std::fs::rename(&temp, &path));
    if result.is_err() {
        // Best effort: the original error is the one worth reporting.
        let _ = std::fs::remove_file(&temp);
    }
    result
}

/// A new, empty temporary file next to `path`. Never opens something that is
/// already there: in a shared folder another user could have placed a link to
/// a file of ours under that name.
#[cfg(not(target_arch = "wasm32"))]
fn create_beside(path: &Path) -> std::io::Result<(std::fs::File, PathBuf)> {
    let mut attempt = 0;
    loop {
        let temp = temp_name(path, attempt);
        let created = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&temp);
        match created {
            Ok(file) => return Ok((file, temp)),
            Err(err) if err.kind() == ErrorKind::AlreadyExists && attempt < 100 => attempt += 1,
            Err(err) => return Err(err),
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn temp_name(path: &Path, attempt: u32) -> PathBuf {
    let mut name = path.as_os_str().to_owned();
    name.push(format!(".{}-{attempt}.tmp", std::process::id()));
    PathBuf::from(name)
}

/// Reads files dropped on the window into `inbox`.
#[cfg(not(target_arch = "wasm32"))]
pub fn receive_dropped(inbox: &Inbox, _ctx: &egui::Context, files: Vec<egui::DroppedFileHandle>) {
    for file in files {
        inbox.push(opened(file.path(), file.bytes(), Wanted::Project));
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
            inbox.push(opened(file.path(), bytes, Wanted::Project));
            ctx.request_repaint();
        });
    }
}

fn opened(path: &Path, bytes: Result<Vec<u8>, String>, what: Wanted) -> FileEvent {
    let name = display_name(path);
    match (bytes, what) {
        (Ok(bytes), Wanted::Project) => FileEvent::Opened {
            name,
            bytes,
            // Browsers only give a file name, which cannot be written to.
            path: cfg!(not(target_arch = "wasm32")).then(|| path.to_owned()),
        },
        (Ok(bytes), what) => FileEvent::Loaded { what, name, bytes },
        (Err(err), _) => FileEvent::Failed(format!("{name}: {err}")),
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
        let event = read_path(Path::new("/definitely/missing/x.sam"), Wanted::Project);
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
    fn exports_get_their_extension() {
        let dir = TempDir::new("export");
        let event = write_export(&dir.0.join("run 1"), Export::Csv, "t\n");
        assert_eq!(event, FileEvent::Exported("run 1.csv".into()));
        assert_eq!(std::fs::read(dir.0.join("run 1.csv")).unwrap(), b"t\n");
        let event = write_export(&dir.0.join("no/a.dxf"), Export::Dxf, "");
        assert!(matches!(event, FileEvent::Failed(e) if e.starts_with("a.dxf: not saved")));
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
        assert_eq!(suggested_name("SLCR.SAM", "csv"), "SLCR.csv");
        assert_eq!(suggested_name("Untitled", EXTENSION), "Untitled.mcraft");
    }

    #[cfg(unix)]
    #[test]
    fn saving_does_not_write_through_a_link_planted_as_the_temporary_file() {
        let dir = TempDir::new("planted-link");
        let target = dir.0.join("bar.mcraft");
        let victim = dir.0.join("victim.txt");
        std::fs::write(&victim, "keep").unwrap();
        let planted = temp_name(&target, 0);
        std::os::unix::fs::symlink(&victim, &planted).unwrap();

        replace_file(&target, "new").unwrap();

        assert_eq!(std::fs::read_to_string(&target).unwrap(), "new");
        assert!(!target.is_symlink());
        assert_eq!(std::fs::read_to_string(&victim).unwrap(), "keep");
        assert!(planted.is_symlink());
    }
}
