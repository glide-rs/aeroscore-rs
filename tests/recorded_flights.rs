//! Checks with recorded flights.
//!
//! Each file in `tests/flights/` is the compressed IGC file of one complete
//! flight. The name of the file gives the reason for the flight and its
//! distance with at most 5 turnpoints. GPS jumps make this distance too large.
//!
//! The TOML file with the same name links to the published flight, or to the
//! results of the competition day. It also has the distances from WeGlide.
//!
//! The IGC files contain no names of persons, aircraft registrations,
//! competition IDs, or serial numbers. The position records (`B`) are
//! unchanged. The comments (`L`) and the signature (`G`) are removed. Many
//! loggers write personal data into comments, also in an encoded form.

use aeroscore::{ContestOptimizer, Fix, Route, RoutePoint};
use claims::assert_le;
use flate2::read::GzDecoder;
use igcfile::{BRecord, HValue, Line, Policy, Reader, Record};
use insta::{assert_snapshot, glob};
use jiff::Timestamp;
use serde::Deserialize;
use std::fmt::Write;
use std::fs::{self, File};
use std::io::Read;
use std::path::Path;

/// The name of each flight, and the distances in meters of its best routes with
/// at most 5 and at most 3 turnpoints.
///
/// The distances come from a different algorithm that is not part of this
/// repository.
const DISTANCES: [(&str, [f64; 2]); 15] = [
    ("local-40km", [40_487.185, 34_335.419]),
    ("wave-210km", [209_573.156, 173_033.954]),
    ("mountains-407km", [406_963.513, 355_176.653]),
    ("no-pressure-altitude-440km", [440_308.975, 318_485.823]),
    ("landout-512km", [511_905.178, 361_759.419]),
    ("slow-logger-528km", [528_447.355, 512_543.978]),
    ("altitude-rule-592km", [591_658.209, 524_651.959]),
    ("altitude-rule-709km", [708_747.309, 538_126.159]),
    ("triangle-776km", [776_402.220, 767_794.780]),
    ("thermals-1023km", [1_022_929.226, 952_771.490]),
    ("wave-1189km", [1_189_238.673, 1_151_326.232]),
    ("altitude-rule-1605km", [1_605_238.522, 1_535_632.092]),
    ("gps-jump-1632km", [1_632_370.352, 1_542_430.528]),
    ("wave-2885km", [2_885_332.546, 2_030_643.247]),
    ("gps-jump-6277km", [6_276_936.447, 6_227_479.772]),
];

/// The largest permitted difference in meters.
///
/// Each of the two algorithms can lose approximately 5 mm.
const TOLERANCE: f64 = 0.01;

fn lines(path: &Path) -> impl Iterator<Item = Line> {
    let mut content = Vec::new();
    let mut decoder = GzDecoder::new(File::open(path).unwrap());
    decoder.read_to_end(&mut content).unwrap();
    Reader::new(content, Policy::lenient()).map(Result::unwrap)
}

/// Returns the valid fixes of a flight with their times, in the order of the
/// file.
///
/// The altitude is the pressure altitude. A file without pressure altitudes
/// contains only zeros for them. The altitude is then the GNSS altitude.
fn fixes(path: &Path) -> Vec<(Timestamp, Fix)> {
    let fixes: Vec<(Timestamp, BRecord)> = lines(path)
        .filter_map(|line| match line.record {
            Record::B(fix) if fix.valid => Some((line.timestamp.unwrap().try_into().unwrap(), fix)),
            _ => None,
        })
        .collect();
    let has_pressure_altitude = fixes.iter().any(|(_, fix)| fix.pressure_altitude != 0);
    fixes
        .into_iter()
        .map(|(time, fix)| {
            let altitude = if has_pressure_altitude {
                fix.pressure_altitude
            } else {
                fix.gnss_altitude
            };
            let fix = Fix::new(fix.lat(), fix.lon(), altitude.into()).unwrap();
            (time, fix)
        })
        .collect()
}

/// Returns the best routes with at most 5 and at most 3 turnpoints.
fn solve(optimizer: &mut ContestOptimizer) -> [Route; 2] {
    let routes = optimizer.solve();
    [routes.free_5_turnpoints, routes.free_3_turnpoints].map(Option::unwrap)
}

#[track_caller]
fn assert_distances(path: &Path, routes: &[Route; 2]) {
    let file_name = path.file_name().unwrap().to_str().unwrap();
    let name = file_name.strip_suffix(".igc.gz").unwrap();
    let (_, distances) = DISTANCES.iter().find(|flight| flight.0 == name).unwrap();
    for (route, expected) in routes.iter().zip(distances) {
        assert_le!((route.distance() - expected).abs(), TOLERANCE, "{name}");
    }
}

fn describe(routes: &[Route; 2]) -> String {
    let mut text = String::new();
    for (turnpoints, route) in [5, 3].iter().zip(routes) {
        let distance = route.distance() / 1000.;
        writeln!(text, "{turnpoints} turnpoints: {distance:.2} km").unwrap();
        for RoutePoint { index, fix } in route.points() {
            let (latitude, longitude, altitude) = (fix.latitude(), fix.longitude(), fix.altitude());
            let position = format!("{latitude:9.5}  {longitude:10.5}");
            writeln!(text, "  fix {index:5}  {position}  {altitude:5} m").unwrap();
        }
    }
    text
}

#[test]
fn complete_flights() {
    glob!("flights/*.igc.gz", |path| {
        let mut optimizer = ContestOptimizer::new();
        for (_, fix) in fixes(path) {
            optimizer.push(fix);
        }
        let routes = solve(&mut optimizer);
        assert_distances(path, &routes);
        assert_snapshot!(describe(&routes));
    });
}

/// Calculates the routes after each fix.
#[test]
#[ignore = "slow, runs in a separate CI job"]
fn flights_in_progress() {
    glob!("flights/*.igc.gz", |path| {
        let mut optimizer = ContestOptimizer::new();
        for (_, fix) in fixes(path) {
            optimizer.push(fix);
            optimizer.solve();
        }
        assert_distances(path, &solve(&mut optimizer));
    });
}

#[derive(Deserialize)]
struct Metadata {
    weglide: Option<WeGlide>,
}

/// The result that WeGlide publishes for a flight.
#[derive(Deserialize)]
struct WeGlide {
    /// The start of the section without engine or tow.
    start: Timestamp,
    /// The end of this section. A fix at this time is not a part of it.
    end: Timestamp,
    /// The distance with at most 5 turnpoints.
    free_km: f64,
    /// The distance with at most 3 turnpoints.
    ///
    /// WeGlide publishes it only if free distance gives the best DMSt score of
    /// the flight.
    dmst_free_km: Option<f64>,
}

/// Returns `true` if a fix is more than one degree away from the last one.
fn is_gps_jump(last: &Fix, fix: &Fix) -> bool {
    let latitude = fix.latitude() - last.latitude();
    let longitude = fix.longitude() - last.longitude();
    latitude.abs() > 1. || longitude.abs() > 1.
}

/// Compares the results with the distances from WeGlide.
///
/// WeGlide selects the route in a flat projection, so the best route can be
/// longer. It also removes GPS jumps, so this test does the same.
#[test]
fn weglide_distances() {
    let mut table = String::from("turnpoints  WeGlide km  aeroscore km  flight\n");
    glob!("flights/*.toml", |path| {
        let metadata: Metadata = toml::from_str(&fs::read_to_string(path).unwrap()).unwrap();
        let Some(weglide) = metadata.weglide else {
            return;
        };

        let mut optimizer = ContestOptimizer::new();
        let mut last: Option<Fix> = None;
        for (time, fix) in fixes(&path.with_extension("igc.gz")) {
            let is_jump = last.is_some_and(|last| is_gps_jump(&last, &fix));
            if (weglide.start..weglide.end).contains(&time) && !is_jump {
                optimizer.push(fix);
                last = Some(fix);
            }
        }

        let name = path.file_stem().unwrap().to_str().unwrap();
        let [five, three] = solve(&mut optimizer).map(|route| route.distance() / 1000.);
        let row = |turnpoints, weglide, aeroscore| {
            format!("{turnpoints:10}  {weglide:10.2}  {aeroscore:12.2}  {name}\n")
        };
        table += &row(5, weglide.free_km, five);
        if let Some(distance) = weglide.dmst_free_km {
            table += &row(3, distance, three);
        }
    });
    assert_snapshot!(table);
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
    // Includes IGC files without compression
    glob!("flights/*.igc*", |path| {
        for Line { record, .. } in lines(path) {
            assert!(!has_personal_data(&record), "{path:?}: {record:?}");
        }
    });
}
