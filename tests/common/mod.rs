//! Reads the recorded flights in `tests/flights/`.

use aeroscore::Fix;
use flate2::read::GzDecoder;
use igcfile::{BRecord, Line, Policy, Reader, Record};
use jiff::Timestamp;
use std::fs::File;
use std::io::Read;
use std::path::Path;

/// Returns the lines of a compressed IGC file.
pub fn lines(path: &Path) -> impl Iterator<Item = Line> {
    let mut content = Vec::new();
    let mut decoder = GzDecoder::new(File::open(path).unwrap());
    decoder.read_to_end(&mut content).unwrap();
    Reader::new(content, Policy::lenient()).map(Result::unwrap)
}

/// Returns the valid fixes of a flight in the order of the file.
///
/// The times are Unix timestamps.
///
/// The altitude is the pressure altitude. A file without pressure altitudes
/// contains only zeros for them. The altitude is then the GNSS altitude.
pub fn fixes(path: &Path) -> Vec<Fix> {
    let fixes: Vec<(i32, BRecord)> = lines(path)
        .filter_map(|line| match line.record {
            Record::B(fix) if fix.valid => {
                let time: Timestamp = line.timestamp.unwrap().try_into().unwrap();
                Some((time.as_second().try_into().unwrap(), fix))
            }
            _ => None,
        })
        .collect();
    let has_pressure_altitude = fixes.iter().any(|(_, fix)| fix.pressure_altitude != 0.);
    fixes
        .into_iter()
        .map(|(time, fix)| {
            let altitude = if has_pressure_altitude {
                fix.pressure_altitude
            } else {
                fix.gnss_altitude
            };
            Fix::new(time, fix.lat(), fix.lon(), altitude as i32).unwrap()
        })
        .collect()
}
