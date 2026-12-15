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

use aeroscore::{
    AreaBonus, ClosingRoute, ContestOptimizer, DmstFreeRoute, FinalGlide, Fix, Line, OutAndReturn,
    ProjectedPoint, ProjectedRoute, Route, RoutePoint, Routes, Triangle,
};
use anstream::{eprintln, println};
use geographiclib_rs::{Geodesic, InverseGeodesic};
use serde_json::{Map, Value, json};
use std::error::Error;
use std::path::{Path, PathBuf};
use std::{env, fs, iter};

mod common;

const PAGE: &str = include_str!("build_map.html");

/// The shortest time in seconds between two moments on the page.
const INTERVAL: i32 = 30;

const GLIDE_RATIO: f64 = 45.;

fn main() -> Result<(), Box<dyn Error>> {
    let path = env::args_os().nth(1).map(PathBuf::from);
    let path = path.ok_or("missing argument: path of the IGC file")?;

    let fixes = common::read_fixes(&path)?;
    let home = fixes.first().ok_or("the file contains no valid fixes")?;
    let (latitude, longitude) = (home.latitude(), home.longitude());
    let glide = FinalGlide::new(latitude, longitude, home.altitude(), GLIDE_RATIO)?;

    let mut optimizer = ContestOptimizer::all();
    let mut track = Vec::new();
    let mut moments = Vec::new();
    let mut next_moment = home.time();
    for (i, &fix) in fixes.iter().enumerate() {
        if let Err(error) = optimizer.push(fix) {
            eprintln!("Skipped {error}");
        } else {
            track.push(fix);
        }
        if fix.time() >= next_moment || i == fixes.len() - 1 {
            moments.push(moment(&mut optimizer, glide, track.len() - 1));
            next_moment = fix.time() + INTERVAL;
        }
    }

    let data = json!({
        "name": path.file_name().map(|name| name.to_string_lossy()),
        "glideRatio": GLIDE_RATIO,
        "fixes": track.iter().map(position).collect::<Vec<_>>(),
        "times": track.iter().map(Fix::time).collect::<Vec<_>>(),
        "moments": moments,
    });
    // A `<` in the file name could end the script element.
    let data = data.to_string().replace('<', "\\u003c");

    let page_path = page_path(&path);
    fs::write(&page_path, PAGE.replace("{{DATA}}", &data))?;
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

/// Returns the routes, the projections, and the scores for the fixes so far.
///
/// `fix` is the index of the last one.
fn moment(optimizer: &mut ContestOptimizer, glide: FinalGlide, fix: usize) -> Value {
    let routes = optimizer.solve();
    let home = optimizer.project(glide);
    let closing = optimizer.project_closing();
    json!({
        "fix": fix,
        "routes": {
            "free5": routes.free_5_turnpoints.as_ref().map(free_route),
            "free3": routes.free_3_turnpoints.as_ref().map(free_route),
            "triangle": routes.triangle.as_ref().map(triangle),
            "outAndReturn": routes.out_and_return.as_ref().map(out_and_return),
            "straightLine": routes.straight_line.as_ref().map(line),
            "olcDistance": routes.olc_distance.as_ref().map(line),
            "speed2": routes.speed_2_turnpoints.as_ref().map(free_route),
            "speed3": routes.speed_3_turnpoints.as_ref().map(free_route),
        },
        "projections": {
            "free5": home.free_5_turnpoints.as_ref().and_then(projected_route),
            "free3": home.free_3_turnpoints.as_ref().and_then(projected_route),
            "triangle": closing.triangle.as_ref().map(closing_route),
            "outAndReturn": closing.out_and_return.as_ref().map(closing_route),
        },
        "levelDistance": home.level_distance().round(),
        "scores": scores(&routes),
    })
}

fn free_route(route: &Route) -> Value {
    let points = route.points();
    let (start, finish) = (points[0], points[points.len() - 1]);
    flown(route.distance(), start, points, finish, &legs(points))
}

fn triangle(route: &Triangle) -> Value {
    let corners = route.turnpoints();
    let legs = triangle_legs(corners);
    flown(
        route.distance(),
        route.start(),
        corners,
        route.finish(),
        &legs,
    )
}

fn out_and_return(route: &OutAndReturn) -> Value {
    let points = [route.start(), route.turnpoint(), route.finish()];
    let legs = legs(&points);
    flown(route.distance(), points[0], &points, points[2], &legs)
}

fn line(line: &Line) -> Value {
    let points = [line.start(), line.finish()];
    flown(
        line.distance(),
        points[0],
        &points,
        points[1],
        &legs(&points),
    )
}

/// Describes a route of recorded fixes.
///
/// The distance and the legs are in meters. `points` are the ends of the legs.
fn flown(
    distance: f64,
    start: RoutePoint,
    points: &[RoutePoint],
    finish: RoutePoint,
    legs: &[f64],
) -> Value {
    json!({
        "distance": centimeters(distance),
        "start": start.index,
        "points": indices(points),
        "finish": finish.index,
        "legs": legs,
        "gap": centimeters(geodesic(&start.fix, &finish.fix)),
    })
}

/// Describes a route that finishes on the way home.
///
/// Returns `None` if the way home does not give a longer route.
fn projected_route(route: &ProjectedRoute) -> Option<Value> {
    let Some((ProjectedPoint::Glide(finish), recorded)) = route.points().split_last() else {
        return None;
    };
    let recorded = recorded.iter().filter_map(|point| match point {
        ProjectedPoint::Recorded(point) => Some(point.index),
        ProjectedPoint::Glide(_) => None,
    });
    Some(json!({
        "distance": centimeters(route.distance()),
        "points": recorded.collect::<Vec<_>>(),
        "finish": [finish.latitude(), finish.longitude(), finish.altitude()],
    }))
}

/// Describes a route that the glider completes with a flight back to the start.
fn closing_route(route: &ClosingRoute) -> Value {
    json!({
        "distance": centimeters(route.distance()),
        "start": route.start().index,
        "points": indices(route.turnpoints()),
        "distanceToStart": route.distance_to_start().round(),
        "bearingToStart": route.bearing_to_start().round(),
        "minFinishAltitude": route.min_finish_altitude(),
    })
}

/// Returns the points of each contest, and the routes that they come from.
fn scores(routes: &Routes) -> Value {
    let mut scores = Map::new();
    let mut add = |contest: &str, points: f64, routes: &[&str]| {
        let score = json!({ "points": centimeters(points), "routes": routes });
        scores.insert(contest.into(), score);
    };
    if let Some(score) = routes.weglide() {
        let bonus = match score.area_bonus() {
            AreaBonus::Triangle(_) => "triangle",
            AreaBonus::OutAndReturn(_) => "outAndReturn",
        };
        add("weglideFree", score.points(), &["free5", bonus]);
    }
    if let Some(score) = routes.dmst_free() {
        let route = match score.route() {
            DmstFreeRoute::FreeDistance(_) => "free3",
            DmstFreeRoute::Triangle(_) => "triangle",
            DmstFreeRoute::OutAndReturn(_) => "outAndReturn",
            DmstFreeRoute::StraightLine(_) => "straightLine",
        };
        add("dmstFree", score.points(), &[route]);
    }
    if let Some(score) = routes.olc_plus() {
        let triangle = score.triangle().map(|_| "triangle");
        let routes: Vec<_> = ["free5", "olcDistance"]
            .into_iter()
            .chain(triangle)
            .collect();
        add("olcPlus", score.points(), &routes);
    }
    if let Some(score) = routes.weglide_speed() {
        add("weglideSpeed", score.points(), &["speed2"]);
    }
    if let Some(score) = routes.dmst_speed() {
        add("dmstLeague", score.points(), &["speed2"]);
    }
    if let Some(score) = routes.speed_olc() {
        add("speedOlc", score.points(), &["speed3"]);
    }
    scores.into()
}

/// Returns the latitude, the longitude, and the altitude of a fix.
fn position(fix: &Fix) -> Value {
    json!([fix.latitude(), fix.longitude(), fix.altitude()])
}

fn indices(points: &[RoutePoint]) -> Vec<usize> {
    points.iter().map(|point| point.index).collect()
}

/// Returns the distances between consecutive points in meters.
fn legs(points: &[RoutePoint]) -> Vec<f64> {
    let legs = points.windows(2);
    legs.map(|ends| centimeters(geodesic(&ends[0].fix, &ends[1].fix)))
        .collect()
}

/// Returns the lengths of the three sides in meters.
fn triangle_legs(corners: &[RoutePoint; 3]) -> Vec<f64> {
    let closed: Vec<_> = corners
        .iter()
        .copied()
        .chain(iter::once(corners[0]))
        .collect();
    legs(&closed)
}

/// Returns the distance between two fixes on the WGS84 ellipsoid in meters.
///
/// The page checks the rules with these distances.
fn geodesic(a: &Fix, b: &Fix) -> f64 {
    Geodesic::wgs84().inverse(a.latitude(), a.longitude(), b.latitude(), b.longitude())
}

/// Rounds a value to two decimals.
fn centimeters(value: f64) -> f64 {
    (value * 100.).round() / 100.
}
