//! Writes a web page that shows the best routes of an IGC file on a map.
//!
//! ```text
//! cargo run --release --example build_map -- tests/flights/triangle-776km.igc.gz
//! ```
//!
//! The page is next to the IGC file, in this case `triangle-776km.html`. The
//! example replaces an existing file with this name.
//!
//! The page shows the routes at each moment of the flight, and the projections
//! of the routes that the glider could complete from there. It needs an internet
//! connection for MapLibre and for the map.
//!
//! The first fix is the home for the projections. The example uses all valid
//! fixes, so aerotows and engine runs can increase the scores.

use anstream::println;
use std::error::Error;
use std::path::{Path, PathBuf};
use std::{env, fs};

mod common;
mod flight_page;

fn main() -> Result<(), Box<dyn Error>> {
    let path = env::args_os().nth(1).map(PathBuf::from);
    let path = path.ok_or("missing argument: path of the IGC file")?;

    let fixes = common::parse_fixes(&path, fs::read(&path)?)?;
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let page = flight_page::render(&name, &fixes, |_| {})?;

    let page_path = page_path(&path);
    fs::write(&page_path, page)?;
    println!("Created {}", page_path.display());

    Ok(())
}

/// Returns the path of the web page for an IGC file.
///
/// The extension `html` replaces `igc` or `igc.gz`.
fn page_path(path: &Path) -> PathBuf {
    if path.extension().is_some_and(|extension| extension == "gz") {
        path.with_extension("").with_extension("html")
    } else {
        path.with_extension("html")
    }
}
