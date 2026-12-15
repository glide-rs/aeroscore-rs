//! Reads IGC files for the examples.

use aeroscore::Fix;
use anstream::eprintln;
use flate2::read::GzDecoder;
use igcfile::{Policy, Reader, Record};
use jiff::Timestamp;
use std::error::Error;
use std::io::Read;
use std::path::Path;
use std::{fs, io};

/// Returns the valid fixes of an IGC file, and prints a warning for each line
/// that is not readable.
///
/// The file can be compressed with gzip.
pub fn read_fixes(path: &Path) -> Result<Vec<Fix>, Box<dyn Error>> {
    let mut records = Vec::new();
    for line in Reader::new(read_file(path)?, Policy::lenient()) {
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
    let has_pressure_altitude = records.iter().any(|(_, fix)| fix.pressure_altitude != 0);

    let fixes = records.into_iter().map(|(time, fix)| {
        let time = time.as_second().try_into()?;
        let altitude = if has_pressure_altitude {
            fix.pressure_altitude
        } else {
            fix.gnss_altitude
        };
        Ok(Fix::new(time, fix.lat(), fix.lon(), altitude.into())?)
    });
    fixes.collect()
}

/// Returns the content of a file, decompressed if its extension is `gz`.
fn read_file(path: &Path) -> io::Result<Vec<u8>> {
    let content = fs::read(path)?;
    if path.extension().is_none_or(|extension| extension != "gz") {
        return Ok(content);
    }
    let mut decompressed = Vec::new();
    GzDecoder::new(&content[..]).read_to_end(&mut decompressed)?;
    Ok(decompressed)
}
