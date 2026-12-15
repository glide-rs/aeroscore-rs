//! Prints the best routes and the contest scores of an IGC file.
//!
//! ```text
//! cargo run --release --example igc_scores -- tests/flights/triangle-776km.igc.gz
//! ```
//!
//! The file can be compressed with gzip. The points do not include the handicap
//! factor of the glider type. The example uses all valid fixes, so aerotows and
//! engine runs can increase the scores.

use aeroscore::{AreaBonus, ContestOptimizer, DmstFreeRoute, Fix, Route, RoutePoint, Routes};
use anstream::{eprintln, print, println};
use anstyle::Style;
use flate2::read::GzDecoder;
use igcfile::{Policy, Reader, Record};
use jiff::Timestamp;
use std::error::Error;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::{env, fs, io};

const BOLD: Style = Style::new().bold();
const DIMMED: Style = Style::new().dimmed();

fn main() -> Result<(), Box<dyn Error>> {
    let path = env::args_os().nth(1).map(PathBuf::from);
    let path = path.ok_or("missing argument: path of the IGC file")?;

    let fixes = parse_fixes(read_file(&path)?)?;
    let (Some(first), Some(last)) = (fixes.first(), fixes.last()) else {
        return Err("the file contains no valid fixes".into());
    };

    let mut optimizer = ContestOptimizer::all();
    for &fix in &fixes {
        if let Err(error) = optimizer.push(fix) {
            eprintln!("Skipped {error}");
        }
    }
    let routes = optimizer.solve();

    let date = Timestamp::from_second(first.time().into())?.strftime("%F");
    let (start, end) = (time_of_day(first), time_of_day(last));
    let count = fixes.len();
    println!("{BOLD}Flight on {date}{BOLD:#}, {start} to {end} UTC, {count} fixes");
    println!();
    let note = "Note: Aerotows and engine runs are not excluded and can increase the scores.";
    println!("{DIMMED}{note}{DIMMED:#}");
    println!();
    print_routes(&routes);
    println!();
    print_scores(&routes);

    Ok(())
}

/// Prints a table with the distance, the times, and the average speed of each
/// route.
fn print_routes(routes: &Routes) {
    println!(
        "{DIMMED}{:<28} {:>10}  {:<8}  {:<8}  {:<8}  {:>10}{DIMMED:#}",
        "ROUTE", "DISTANCE", "START", "FINISH", "DURATION", "SPEED"
    );
    print_turnpoint_route("Free distance, 5 turnpoints", &routes.free_5_turnpoints);
    print_turnpoint_route("Free distance, 3 turnpoints", &routes.free_3_turnpoints);
    if let Some(r) = &routes.triangle {
        print_route("FAI triangle", r.distance(), r.start(), r.finish());
    }
    if let Some(r) = &routes.out_and_return {
        print_route("Out-and-return", r.distance(), r.start(), r.finish());
    }
    if let Some(r) = &routes.straight_line {
        print_route("Straight line", r.distance(), r.start(), r.finish());
    }
    if let Some(r) = &routes.olc_distance {
        print_route("OLC Distance", r.distance(), r.start(), r.finish());
    }
    print_turnpoint_route("Speed route, 2 turnpoints", &routes.speed_2_turnpoints);
    print_turnpoint_route("Speed route, 3 turnpoints", &routes.speed_3_turnpoints);
}

fn print_turnpoint_route(name: &str, route: &Option<Route>) {
    if let Some(route) = route
        && let (Some(start), Some(finish)) = (route.points().first(), route.points().last())
    {
        print_route(name, route.distance(), *start, *finish);
    }
}

/// Prints one row of the table in [`print_routes()`].
///
/// `distance` is in meters.
fn print_route(name: &str, distance: f64, start: RoutePoint, finish: RoutePoint) {
    let kilometers = distance / 1000.;
    let seconds = finish.fix.time() - start.fix.time();
    let duration = clock(seconds);
    let (start, finish) = (time_of_day(&start.fix), time_of_day(&finish.fix));
    print!("{name:<28} {kilometers:>7.2} km  {start}  {finish}  {duration}");
    // A route that stays at one fix has no speed.
    if seconds > 0 {
        let speed = kilometers / (f64::from(seconds) / 3600.);
        print!("  {speed:>5.1} km/h");
    }
    println!();
}

/// Prints the points of each contest, and the routes that they come from.
fn print_scores(routes: &Routes) {
    println!(
        "{DIMMED}{:<28} {:>10}  {:>6}  {:>8}{DIMMED:#}",
        "CONTEST", "DISTANCE", "FACTOR", "POINTS"
    );
    if let Some(score) = routes.weglide() {
        let bonus = match score.area_bonus() {
            AreaBonus::Triangle(route) => ("FAI triangle", route.distance(), 0.3),
            AreaBonus::OutAndReturn(route) => ("Out-and-return", route.distance(), 0.2),
        };
        let free_distance = ("Free distance", score.free_distance().distance(), 1.);
        print_score("WeGlide Free", score.points(), &[free_distance, bonus]);
    }
    if let Some(score) = routes.dmst_free() {
        let route = match score.route() {
            DmstFreeRoute::FreeDistance(route) => ("Free distance", route.distance(), 1.),
            DmstFreeRoute::Triangle(route) => ("FAI triangle", route.distance(), 1.4),
            DmstFreeRoute::OutAndReturn(route) => ("Out-and-return", route.distance(), 1.3),
            DmstFreeRoute::StraightLine(line) => ("Straight line", line.distance(), 1.3),
        };
        print_score("DMSt Free", score.points(), &[route]);
    }
    if let Some(score) = routes.olc_plus() {
        let mut parts = vec![("OLC Classic", score.classic().distance(), 1.)];
        if let Some(triangle) = score.triangle() {
            parts.push(("FAI triangle", triangle.distance(), 0.3));
        }
        parts.push(("OLC Distance", score.olc_distance().distance(), 0.3));
        print_score("OLC Plus", score.points(), &parts);
    }
    // The contests divide the distance by 2 hours, also if the route needs less
    // time. This gives 0.5 points for each kilometer.
    let speed_scores = [
        ("WeGlide Speed", routes.weglide_speed()),
        ("DMSt League", routes.dmst_speed()),
        ("Speed-OLC", routes.speed_olc()),
    ];
    for (contest, score) in speed_scores {
        if let Some(score) = score {
            let route = ("Speed route", score.route().distance(), 0.5);
            print_score(contest, score.points(), &[route]);
        }
    }
}

/// Prints the points of a contest, and one row for each route that counts.
///
/// Each route has a name, a distance in meters, and the points for each
/// kilometer.
fn print_score(contest: &str, points: f64, routes: &[(&str, f64, f64)]) {
    println!("{BOLD}{contest:<48} {points:>8.2}{BOLD:#}");
    for (name, distance, factor) in routes {
        let kilometers = distance / 1000.;
        let points = factor * kilometers;
        println!("  {name:<26} {kilometers:>7.2} km  {factor:>6.1}  {points:>8.2}");
    }
}

/// Returns the UTC time of a fix.
fn time_of_day(fix: &Fix) -> String {
    clock(fix.time().rem_euclid(24 * 60 * 60))
}

/// Formats a number of seconds as hours, minutes, and seconds.
fn clock(seconds: i32) -> String {
    let minutes = seconds / 60;
    format!(
        "{:02}:{:02}:{:02}",
        minutes / 60,
        minutes % 60,
        seconds % 60
    )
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

/// Returns the valid fixes of an IGC file, and prints a warning for each line
/// that is not readable.
fn parse_fixes(content: Vec<u8>) -> Result<Vec<Fix>, Box<dyn Error>> {
    let mut records = Vec::new();
    for line in Reader::new(content, Policy::lenient()) {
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
