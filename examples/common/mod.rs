//! Parses IGC files for the examples.

use aeroscore::Fix;
use anstream::eprintln;
use flate2::read::GzDecoder;
use igcfile::{Policy, Reader, Record};
use jiff::Timestamp;
use std::error::Error;
use std::io::{self, Read};
use std::path::Path;

/// Returns the valid fixes of an IGC file, and prints a warning for each line
/// that is not readable.
///
/// The content must be compressed with gzip if the extension of `path` is `gz`.
pub fn parse_fixes(path: &Path, content: Vec<u8>) -> Result<Vec<Fix>, Box<dyn Error>> {
    let mut records = Vec::new();
    for line in Reader::new(decompress(path, content)?, Policy::lenient()) {
        let line = match line {
            Ok(line) => line,
            Err(error) => {
                eprintln!("Skipped {error}");
                continue;
            }
        };
        if let (Record::B(fix), Some(time)) = (line.record, line.timestamp)
            && fix.valid
        {
            records.push((Timestamp::try_from(time)?, fix));
        }
    }

    // All fixes must use the same altitude source. Loggers without a pressure
    // sensor write zeros for the pressure altitude.
    let has_pressure_altitude = records.iter().any(|(_, fix)| fix.pressure_altitude != 0.);

    let fixes = records.into_iter().map(|(time, fix)| {
        let time = time.as_second().try_into()?;
        let altitude = if has_pressure_altitude {
            fix.pressure_altitude
        } else {
            fix.gnss_altitude
        };
        Ok(Fix::new(time, fix.lat(), fix.lon(), altitude as i32)?)
    });
    fixes.collect()
}

/// Returns the content of a file, decompressed if its extension is `gz`.
fn decompress(path: &Path, content: Vec<u8>) -> io::Result<Vec<u8>> {
    if path.extension().is_none_or(|extension| extension != "gz") {
        return Ok(content);
    }
    let mut decompressed = Vec::new();
    GzDecoder::new(&content[..]).read_to_end(&mut decompressed)?;
    Ok(decompressed)
}
