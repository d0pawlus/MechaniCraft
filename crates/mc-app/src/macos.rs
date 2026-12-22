//! The parts of macOS that the window library leaves out: a menu bar that hides
//! the application, and a question about unsaved changes when the system asks
//! the application to quit (Dock, logout, Cmd+Q).

use std::sync::atomic::{AtomicBool, Ordering};

use objc2::ffi::class_addMethod;
use objc2::rc::Retained;
use objc2::runtime::{AnyClass, AnyObject, Imp, Sel};
use objc2::{MainThreadMarker, MainThreadOnly, sel};
use objc2_app_kit::{
    NSApplication, NSApplicationTerminateReply, NSEventModifierFlags, NSMenu, NSMenuItem,
    NSRequestUserAttentionType,
};
use objc2_foundation::NSString;

/// Whether quitting now would lose something.
static UNSAVED: AtomicBool = AtomicBool::new(false);

/// Tells the system-wide quit whether it may go ahead without a question.
pub(crate) fn set_unsaved(unsaved: bool) {
    UNSAVED.store(unsaved, Ordering::Relaxed);
}

/// Adds the menu bar and makes quitting ask about unsaved changes. Has to run
/// on the main thread once the event loop exists; does nothing otherwise.
pub fn install() {
    let Some(mtm) = MainThreadMarker::new() else {
        return;
    };
    let app = NSApplication::sharedApplication(mtm);
    if ask_before_quitting(&app) {
        app.setMainMenu(Some(&menu_bar(mtm)));
    }
}

/// Gives the application delegate, which belongs to winit, the method that
/// AppKit calls before it quits. Returns whether that worked: without it the
/// menu must not offer to quit.
fn ask_before_quitting(app: &NSApplication) -> bool {
    let Some(delegate) = app.delegate() else {
        return false;
    };
    let object: &AnyObject = (*delegate).as_ref();
    let class: *const AnyClass = object.class();
    type Method =
        extern "C-unwind" fn(&AnyObject, Sel, &NSApplication) -> NSApplicationTerminateReply;
    // SAFETY: the function has the signature that `applicationShouldTerminate:`
    // is documented with, and the type string describes the same: it returns an
    // NSUInteger and takes self, the selector and an object. A class can get new
    // methods at any time.
    unsafe {
        let method = std::mem::transmute::<Method, Imp>(should_terminate);
        let selector = sel!(applicationShouldTerminate:);
        class_addMethod(class.cast_mut(), selector, method, c"Q@:@".as_ptr()).as_bool()
    }
}

/// Lets the application quit, or closes its window like the red button does:
/// that asks about the changes and quits after the answer.
extern "C-unwind" fn should_terminate(
    _delegate: &AnyObject,
    _selector: Sel,
    app: &NSApplication,
) -> NSApplicationTerminateReply {
    if !UNSAVED.load(Ordering::Relaxed) {
        return NSApplicationTerminateReply::TerminateNow;
    }
    let windows = app.windows();
    if let Some(window) = windows.iter().find(|w| w.canBecomeMainWindow()) {
        // The question has to be seen, also when the window is in the Dock.
        #[allow(deprecated)] // The replacement needs macOS 14.
        app.activateIgnoringOtherApps(true);
        window.makeKeyAndOrderFront(None);
        // macOS may refuse to activate an application that is in the background.
        window.orderFrontRegardless();
        app.requestUserAttention(NSRequestUserAttentionType::CriticalRequest);
        window.performClose(None);
    }
    NSApplicationTerminateReply::TerminateCancel
}

fn menu_bar(mtm: MainThreadMarker) -> Retained<NSMenu> {
    let command = NSEventModifierFlags::Command;
    let app_menu = NSMenu::new(mtm);
    let about = sel!(orderFrontStandardAboutPanel:);
    add(&app_menu, "About MechaniCraft", about, "", command);
    app_menu.addItem(&NSMenuItem::separatorItem(mtm));
    add(&app_menu, "Hide MechaniCraft", sel!(hide:), "h", command);
    let others = sel!(hideOtherApplications:);
    let option = command | NSEventModifierFlags::Option;
    add(&app_menu, "Hide Others", others, "h", option);
    let all = sel!(unhideAllApplications:);
    add(&app_menu, "Show All", all, "", command);
    app_menu.addItem(&NSMenuItem::separatorItem(mtm));
    add(
        &app_menu,
        "Quit MechaniCraft",
        sel!(terminate:),
        "q",
        command,
    );

    let window_menu = NSMenu::initWithTitle(NSMenu::alloc(mtm), &NSString::from_str("Window"));
    let minimize = sel!(performMiniaturize:);
    add(&window_menu, "Minimize", minimize, "m", command);
    add(&window_menu, "Zoom", sel!(performZoom:), "", command);

    let bar = NSMenu::new(mtm);
    for menu in [app_menu, window_menu] {
        let item = NSMenuItem::new(mtm);
        item.setSubmenu(Some(&menu));
        bar.addItem(&item);
    }
    bar
}

/// Adds an item whose `action` goes to whatever object handles it.
fn add(menu: &NSMenu, title: &str, action: Sel, key: &str, modifiers: NSEventModifierFlags) {
    let (title, key) = (NSString::from_str(title), NSString::from_str(key));
    // SAFETY: the actions are standard ones that take the sender.
    let item = unsafe { menu.addItemWithTitle_action_keyEquivalent(&title, Some(action), &key) };
    item.setKeyEquivalentModifierMask(modifiers);
}
