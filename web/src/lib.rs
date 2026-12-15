//! Creates the page of the `build_map` example in the browser.
//!
//! ```text
//! wasm-pack build web --target web --no-typescript --no-pack --out-dir site/pkg
//! python3 -m http.server --directory web/site
//! ```
//!
//! The demo in `site` runs this code in a worker, because the calculation can
//! take several seconds.

use js_sys::Function;
use std::error::Error;
use std::path::Path;
use wasm_bindgen::prelude::*;

#[path = "../../examples/common/mod.rs"]
mod common;
#[path = "../../examples/flight_page/mod.rs"]
mod flight_page;

/// Returns the HTML of a page that shows the best routes of an IGC file.
///
/// `on_progress` receives the completed share of the calculation, from 0 to 1.
#[wasm_bindgen(js_name = createPage)]
pub fn create_page(
    file_name: &str,
    content: Vec<u8>,
    on_progress: &Function,
) -> Result<String, JsError> {
    let on_progress = |share: f64| {
        let result = on_progress.call1(&JsValue::NULL, &share.into());
        result.expect("the progress callback should not throw");
    };
    render(file_name, content, on_progress).map_err(|error| JsError::new(&error.to_string()))
}

fn render(
    file_name: &str,
    content: Vec<u8>,
    on_progress: impl FnMut(f64),
) -> Result<String, Box<dyn Error>> {
    let fixes = common::parse_fixes(Path::new(file_name), content)?;
    flight_page::render(file_name, &fixes, on_progress)
}

#[cfg(test)]
mod tests {
    use super::*;

    const FLIGHT: &[u8] = include_bytes!("../../tests/flights/local-40km.igc.gz");

    #[test]
    fn progress_increases_until_the_page_is_complete() {
        let mut shares = Vec::new();
        let page = render("local-40km.igc.gz", FLIGHT.to_vec(), |share| {
            shares.push(share);
        });

        assert!(page.unwrap().contains(r#""name":"local-40km.igc.gz""#));
        assert!(shares.len() > 100);
        assert!(shares.is_sorted_by(|a, b| a < b));
        assert!(shares[0] > 0.);
        assert_eq!(shares.last(), Some(&1.));
    }

    #[test]
    fn files_without_fixes_return_an_error() {
        let error = render("notes.txt", b"not a flight".to_vec(), |_| {}).unwrap_err();
        assert_eq!(error.to_string(), "the file contains no valid fixes");
    }
}
