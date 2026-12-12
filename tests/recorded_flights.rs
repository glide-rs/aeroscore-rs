//! Checks with recorded flights.
//!
//! Each file in `tests/flights/` is the compressed IGC file of one complete
//! flight. The name of the file gives the reason for the flight and its
//! distance with at most 5 turnpoints. GPS jumps make this distance too large.
//!
//! The files contain no names of persons, aircraft registrations, competition
//! IDs, or serial numbers. The position records (`B`) are unchanged. The
//! comments (`L`) and the signature (`G`) are removed. Many loggers write
//! personal data into comments, also in an encoded form.

use flate2::read::GzDecoder;
use igcfile::{HValue, Policy, Reader, Record};
use insta::glob;
use std::fs::File;
use std::io::Read;
use std::path::Path;

fn records(path: &Path) -> impl Iterator<Item = Record> {
    let mut content = Vec::new();
    let mut decoder = GzDecoder::new(File::open(path).unwrap());
    decoder.read_to_end(&mut content).unwrap();
    Reader::new(content, Policy::lenient()).map(|line| line.unwrap().record)
}

fn has_personal_data(record: &Record) -> bool {
    match record {
        Record::A(logger) => logger.serial.as_bytes() != b"XXX",
        Record::G(_) | Record::L(_) => true,
        Record::H(header) => match &header.value {
            HValue::Pilot(text)
            | HValue::SecondCrewMember(text)
            | HValue::GliderId(text)
            | HValue::CompetitionId(text)
            // Contains the serial number of the sensor
            | HValue::PropulsionSensor(text) => !text.as_bytes().is_empty(),
            HValue::Other { .. } => true,
            _ => false,
        },
        _ => false,
    }
}

#[test]
fn no_personal_data() {
    // Includes files with a wrong extension
    glob!("flights/*", |path| {
        for record in records(path) {
            assert!(!has_personal_data(&record), "{path:?}: {record:?}");
        }
    });
}
