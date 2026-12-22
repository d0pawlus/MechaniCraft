//! Browser services: downloads and the unsaved-changes guard.

use eframe::wasm_bindgen::{JsCast, JsValue};

/// Offers `text` as a file download named `name`.
pub fn download(name: &str, text: &str) -> Result<(), String> {
    start_download(name, text).map_err(|err| format!("{name}: {err:?}"))
}

fn start_download(name: &str, text: &str) -> Result<(), JsValue> {
    let document = web_sys::window()
        .and_then(|w| w.document())
        .ok_or("no document")?;
    let blob = web_sys::Blob::new_with_str_sequence(&js_sys::Array::of1(&text.into()))?;
    // The browser reads the URL after this call returns, so it is not revoked
    // here; it lives until the page closes.
    let url = web_sys::Url::create_object_url_with_blob(&blob)?;
    let link: web_sys::HtmlAnchorElement = document.create_element("a")?.unchecked_into();
    link.set_href(&url);
    link.set_download(name);
    link.click();
    Ok(())
}

/// Makes the browser ask before the page is closed while `dirty`.
pub fn guard_unload(dirty: bool) {
    let Some(window) = web_sys::window() else {
        return;
    };
    let handler = dirty.then(|| {
        js_sys::Function::new_with_args(
            "event",
            "event.preventDefault(); event.returnValue = true;",
        )
    });
    window.set_onbeforeunload(handler.as_ref());
}
