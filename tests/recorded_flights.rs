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

use aeroscore::{
    AreaBonus, ContestOptimizer, DmstFreeRoute, DmstFreeScore, FinalGlide, Fix, Line as RouteLine,
    OlcPlusScore, OutAndReturn, ProjectedPoint, ProjectedRoutes, Route, RoutePoint, RouteSet,
    Routes, SpeedScore, Triangle, WeGlideScore,
};
use claims::assert_le;
use common::{fixes, lines};
use geographiclib_rs::{DirectGeodesic, Geodesic, InverseGeodesic};
use igcfile::{HValue, Line, Record};
use insta::{assert_snapshot, glob};
use jiff::Timestamp;
use serde::Deserialize;
use std::fmt::Write;
use std::fs;
use std::path::{Path, PathBuf};

mod common;

/// The name of each flight, and the distances in meters of its best routes with
/// at most 5 and at most 3 turnpoints.
///
/// The distances come from a different algorithm that is not part of this
/// repository.
const DISTANCES: [(&str, [f64; 2]); 15] = [
    ("local-40km", [40_487.185, 34_335.419]),
    ("wave-210km", [209_573.156, 173_049.652]),
    ("mountains-407km", [406_963.513, 355_176.653]),
    ("no-pressure-altitude-440km", [440_308.975, 318_485.823]),
    ("landout-512km", [511_905.178, 361_759.419]),
    ("slow-logger-528km", [528_447.355, 512_543.978]),
    ("altitude-rule-592km", [591_658.209, 524_651.959]),
    ("altitude-rule-709km", [708_914.652, 538_291.948]),
    ("triangle-776km", [776_402.220, 767_794.780]),
    ("thermals-1023km", [1_022_929.226, 952_771.490]),
    ("wave-1189km", [1_189_238.673, 1_151_326.232]),
    ("altitude-rule-1605km", [1_605_259.063, 1_535_664.107]),
    ("gps-jump-1632km", [1_632_370.352, 1_542_430.528]),
    ("wave-2885km", [2_885_332.546, 2_030_643.247]),
    ("gps-jump-6277km", [6_276_936.447, 6_227_479.772]),
];

/// The name of each flight, and the distances in meters of its largest FAI
/// triangle and of its best out-and-return.
///
/// These distances also come from a different algorithm.
const CLOSED_DISTANCES: [(&str, [f64; 2]); 15] = [
    ("local-40km", [31_933.486, 21_851.159]),
    ("wave-210km", [98_770.841, 75_268.952]),
    ("mountains-407km", [306_149.003, 241_942.482]),
    ("no-pressure-altitude-440km", [21_116.177, 158_709.194]),
    ("landout-512km", [24_406.981, 182_949.991]),
    ("slow-logger-528km", [502_586.813, 349_207.570]),
    ("altitude-rule-592km", [349_782.257, 317_544.746]),
    ("altitude-rule-709km", [360_947.824, 287_540.937]),
    ("triangle-776km", [757_710.802, 608_816.297]),
    ("thermals-1023km", [206_234.875, 834_494.137]),
    ("wave-1189km", [19_716.237, 193_090.351]),
    ("altitude-rule-1605km", [7_842.625, 68_036.829]),
    ("gps-jump-1632km", [448_888.938, 1_174_765.588]),
    ("wave-2885km", [94_778.568, 1_040_272.719]),
    ("gps-jump-6277km", [268_861.670, 6_097_432.061]),
];

/// The name of each flight, and the distances in meters of its straight line and
/// of its OLC Distance.
///
/// These distances also come from a different algorithm.
const LINE_DISTANCES: [(&str, [f64; 2]); 15] = [
    ("local-40km", [11_954.789, 10_924.474]),
    ("wave-210km", [52_555.454, 29_150.677]),
    ("mountains-407km", [146_156.584, 117_437.303]),
    ("no-pressure-altitude-440km", [98_359.281, 67_437.875]),
    ("landout-512km", [91_608.420, 80_039.678]),
    ("slow-logger-528km", [188_676.887, 173_861.583]),
    ("altitude-rule-592km", [194_070.766, 156_496.503]),
    ("altitude-rule-709km", [188_433.960, 138_164.483]),
    ("triangle-776km", [304_408.149, 304_406.976]),
    ("thermals-1023km", [428_605.799, 417_247.069]),
    ("wave-1189km", [949_563.578, 856_398.296]),
    ("altitude-rule-1605km", [1_309_798.570, 1_291_057.395]),
    ("gps-jump-1632km", [635_325.522, 496_473.359]),
    ("wave-2885km", [559_211.067, 455_475.144]),
    ("gps-jump-6277km", [3_092_620.222, 3_048_716.030]),
];

/// The name of each flight, and the distances in meters of its best speed
/// routes with at most 2 and at most 3 turnpoints.
///
/// These distances also come from a different algorithm.
const SPEED_DISTANCES: [(&str, [f64; 2]); 15] = [
    ("local-40km", [29_392.670, 34_335.419]),
    ("wave-210km", [108_077.289, 125_221.188]),
    ("mountains-407km", [163_415.133, 167_244.163]),
    ("no-pressure-altitude-440km", [211_092.768, 214_488.861]),
    ("landout-512km", [219_694.517, 224_070.938]),
    ("slow-logger-528km", [265_902.453, 270_215.968]),
    ("altitude-rule-592km", [297_075.191, 300_342.041]),
    ("altitude-rule-709km", [247_921.250, 250_892.915]),
    ("triangle-776km", [229_882.200, 231_878.759]),
    ("thermals-1023km", [258_001.447, 259_036.170]),
    ("wave-1189km", [410_902.955, 423_523.291]),
    ("altitude-rule-1605km", [403_767.861, 408_948.629]),
    ("gps-jump-1632km", [1_349_468.605, 1_384_995.021]),
    ("wave-2885km", [531_171.458, 535_240.125]),
    ("gps-jump-6277km", [6_145_520.246, 6_159_554.741]),
];

/// The largest permitted difference in meters.
///
/// Each of the two algorithms can lose approximately 5 mm.
const TOLERANCE: f64 = 0.01;

/// The largest permitted difference in meters for triangles and speed routes.
const LARGE_TOLERANCE: f64 = 1.;

/// The best routes and the scores of a flight.
///
/// All recorded flights have a triangle.
struct BestRoutes {
    /// The best routes with at most 5 and at most 3 turnpoints.
    free: [Route; 2],
    triangle: Triangle,
    out_and_return: OutAndReturn,
    straight_line: RouteLine,
    olc_distance: RouteLine,
    /// The best speed routes with at most 2 and at most 3 turnpoints.
    speed: [Route; 2],
    weglide: WeGlideScore,
    dmst_free: DmstFreeScore,
    olc_plus: OlcPlusScore,
    weglide_speed: SpeedScore,
    speed_olc: SpeedScore,
}

fn solve(optimizer: &mut ContestOptimizer) -> BestRoutes {
    let routes = optimizer.solve();
    BestRoutes {
        weglide: routes.weglide().unwrap(),
        dmst_free: routes.dmst_free().unwrap(),
        olc_plus: routes.olc_plus().unwrap(),
        weglide_speed: routes.weglide_speed().unwrap(),
        speed_olc: routes.speed_olc().unwrap(),
        free: [routes.free_5_turnpoints, routes.free_3_turnpoints].map(Option::unwrap),
        triangle: routes.triangle.unwrap(),
        out_and_return: routes.out_and_return.unwrap(),
        straight_line: routes.straight_line.unwrap(),
        olc_distance: routes.olc_distance.unwrap(),
        speed: [routes.speed_2_turnpoints, routes.speed_3_turnpoints].map(Option::unwrap),
    }
}

#[track_caller]
fn assert_distances(path: &Path, routes: &BestRoutes) {
    let file_name = path.file_name().unwrap().to_str().unwrap();
    let name = file_name.strip_suffix(".igc.gz").unwrap();
    let (_, distances) = DISTANCES.iter().find(|flight| flight.0 == name).unwrap();
    for (route, expected) in routes.free.iter().zip(distances) {
        assert_le!((route.distance() - expected).abs(), TOLERANCE, "{name}");
    }

    let mut flights = CLOSED_DISTANCES.iter();
    let (_, [triangle, out_and_return]) = flights.find(|flight| flight.0 == name).unwrap();
    let difference = (routes.triangle.distance() - triangle).abs();
    assert_le!(difference, LARGE_TOLERANCE, "{name}");
    let difference = (routes.out_and_return.distance() - out_and_return).abs();
    assert_le!(difference, TOLERANCE, "{name}");

    let mut flights = LINE_DISTANCES.iter();
    let (_, distances) = flights.find(|flight| flight.0 == name).unwrap();
    let lines = [&routes.straight_line, &routes.olc_distance];
    for (line, expected) in lines.iter().zip(distances) {
        assert_le!((line.distance() - expected).abs(), TOLERANCE, "{name}");
    }

    let mut flights = SPEED_DISTANCES.iter();
    let (_, distances) = flights.find(|flight| flight.0 == name).unwrap();
    for (route, expected) in routes.speed.iter().zip(distances) {
        let difference = (route.distance() - expected).abs();
        assert_le!(difference, LARGE_TOLERANCE, "{name}");
        let points = route.points();
        let [start, finish] = [points[0], points[points.len() - 1]].map(|point| point.fix);
        assert_le!(finish.time() - start.time(), 7200, "{name}");
        assert_le!(start.altitude(), finish.altitude(), "{name}");
    }
}

fn describe(routes: &BestRoutes) -> String {
    let mut text = String::new();
    let mut add_route = |name: &str, distance: f64, points: &[RoutePoint]| {
        writeln!(text, "{name}: {:.2} km", distance / 1000.).unwrap();
        for RoutePoint { index, fix } in points {
            let (latitude, longitude, altitude) = (fix.latitude(), fix.longitude(), fix.altitude());
            let position = format!("{latitude:9.5}  {longitude:10.5}");
            writeln!(text, "  fix {index:5}  {position}  {altitude:5} m").unwrap();
        }
    };

    let [five, three] = &routes.free;
    add_route("5 turnpoints", five.distance(), five.points());
    add_route("3 turnpoints", three.distance(), three.points());

    let triangle = &routes.triangle;
    let [a, b, c] = *triangle.turnpoints();
    let points = [triangle.start(), a, b, c, triangle.finish()];
    add_route("FAI triangle", triangle.distance(), &points);

    let route = &routes.out_and_return;
    let points = [route.start(), route.turnpoint(), route.finish()];
    add_route("out-and-return", route.distance(), &points);

    for (name, line) in [
        ("straight line", &routes.straight_line),
        ("OLC Distance", &routes.olc_distance),
    ] {
        add_route(name, line.distance(), &[line.start(), line.finish()]);
    }

    let [two, three] = &routes.speed;
    add_route("speed, 2 turnpoints", two.distance(), two.points());
    add_route("speed, 3 turnpoints", three.distance(), three.points());

    let area_bonus = match routes.weglide.area_bonus() {
        AreaBonus::Triangle(_) => "FAI triangle",
        AreaBonus::OutAndReturn(_) => "out-and-return",
    };
    let dmst_route = match routes.dmst_free.route() {
        DmstFreeRoute::FreeDistance(_) => "3 turnpoints",
        DmstFreeRoute::Triangle(_) => "FAI triangle",
        DmstFreeRoute::OutAndReturn(_) => "out-and-return",
        DmstFreeRoute::StraightLine(_) => "straight line",
    };
    let points = routes.weglide.points();
    writeln!(text, "WeGlide Free: {points:.2} points, {area_bonus}").unwrap();
    let points = routes.dmst_free.points();
    writeln!(text, "DMSt free flight: {points:.2} points, {dmst_route}").unwrap();
    let points = routes.olc_plus.points();
    writeln!(text, "OLC Plus: {points:.2} points").unwrap();
    let points = routes.weglide_speed.points();
    writeln!(text, "WeGlide Speed: {points:.2} points").unwrap();
    let points = routes.speed_olc.points();
    writeln!(text, "Speed-OLC: {points:.2} points").unwrap();
    text
}

#[test]
fn complete_flights() {
    glob!("flights/*.igc.gz", |path| {
        let mut optimizer = ContestOptimizer::all();
        for fix in fixes(path) {
            optimizer.push(fix).unwrap();
        }
        let routes = solve(&mut optimizer);
        assert_distances(path, &routes);
        assert_snapshot!(describe(&routes));
    });
}

/// Creates one test for each flight and each slow check, so that the checks of
/// different flights can run at the same time.
macro_rules! slow_tests {
    ($($test:ident: $name:literal,)*) => {
        /// The names of the flights with slow tests.
        const SLOW_TESTS: &[&str] = &[$($name),*];

        mod flights_in_progress {
            $(
                #[test]
                #[ignore = "slow, runs in a separate CI job"]
                fn $test() {
                    super::flights_in_progress($name);
                }
            )*
        }

        mod projections_in_progress {
            $(
                #[test]
                #[ignore = "slow, runs in a separate CI job"]
                fn $test() {
                    super::projections_in_progress($name);
                }
            )*
        }

        mod closing_routes_in_progress {
            $(
                #[test]
                #[ignore = "slow, runs in a separate CI job"]
                fn $test() {
                    super::closing_routes_in_progress($name);
                }
            )*
        }
    };
}

slow_tests! {
    local_40km: "local-40km",
    wave_210km: "wave-210km",
    mountains_407km: "mountains-407km",
    no_pressure_altitude_440km: "no-pressure-altitude-440km",
    landout_512km: "landout-512km",
    slow_logger_528km: "slow-logger-528km",
    altitude_rule_592km: "altitude-rule-592km",
    altitude_rule_709km: "altitude-rule-709km",
    triangle_776km: "triangle-776km",
    thermals_1023km: "thermals-1023km",
    wave_1189km: "wave-1189km",
    altitude_rule_1605km: "altitude-rule-1605km",
    gps_jump_1632km: "gps-jump-1632km",
    wave_2885km: "wave-2885km",
    gps_jump_6277km: "gps-jump-6277km",
}

#[test]
fn slow_tests_for_all_flights() {
    glob!("flights/*.igc.gz", |path| {
        let file_name = path.file_name().unwrap().to_str().unwrap();
        let name = file_name.strip_suffix(".igc.gz").unwrap();
        assert!(SLOW_TESTS.contains(&name), "{name}");
    });
}

fn flight_path(name: &str, extension: &str) -> PathBuf {
    Path::new("tests/flights").join(format!("{name}.{extension}"))
}

/// Calculates the routes after each fix.
fn flights_in_progress(name: &str) {
    let path = &flight_path(name, "igc.gz");
    let mut optimizer = ContestOptimizer::all();
    for fix in fixes(path) {
        optimizer.push(fix).unwrap();
        optimizer.solve();
    }
    assert_distances(path, &solve(&mut optimizer));
}

#[derive(Deserialize)]
struct Metadata {
    weglide: Option<WeGlide>,
}

/// Returns the fixes in the section without engine or tow, without GPS jumps.
fn section(path: &Path, weglide: &WeGlide) -> Vec<Fix> {
    let section = weglide.start.as_second()..weglide.end.as_second();
    let mut last: Option<Fix> = None;
    fixes(&path.with_extension("igc.gz"))
        .into_iter()
        .filter(|fix| {
            let is_jump = last.is_some_and(|last| is_gps_jump(&last, fix));
            let is_used = section.contains(&fix.time().into()) && !is_jump;
            if is_used {
                last = Some(*fix);
            }
            is_used
        })
        .collect()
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
    /// The perimeter of the largest FAI triangle.
    triangle_km: Option<f64>,
    /// The distance of the best out-and-return.
    out_and_return_km: Option<f64>,
    /// The distance of the straight line.
    straight_line_km: Option<f64>,
    /// The distance of the best speed route with at most 2 turnpoints.
    speed_km: Option<f64>,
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
/// longer. It also removes GPS jumps, so this test does the same. For an
/// out-and-return, it can select another finish. Its straight lines can break
/// the 1000 m rule, see [`DmstFreeRoute::StraightLine`].
#[test]
fn weglide_distances() {
    let mut table = String::from("route           WeGlide km  aeroscore km  flight\n");
    glob!("flights/*.toml", |path| {
        let Some(weglide) = metadata(path).weglide else {
            return;
        };

        let mut optimizer = ContestOptimizer::all();
        for fix in section(path, &weglide) {
            optimizer.push(fix).unwrap();
        }

        let name = path.file_stem().unwrap().to_str().unwrap();
        let routes = solve(&mut optimizer);
        let [five, three] = &routes.free;
        for (route, weglide, aeroscore) in [
            ("5 turnpoints", Some(weglide.free_km), five.distance()),
            ("3 turnpoints", weglide.dmst_free_km, three.distance()),
            (
                "FAI triangle",
                weglide.triangle_km,
                routes.triangle.distance(),
            ),
            (
                "out-and-return",
                weglide.out_and_return_km,
                routes.out_and_return.distance(),
            ),
            (
                "straight line",
                weglide.straight_line_km,
                routes.straight_line.distance(),
            ),
            ("speed", weglide.speed_km, routes.speed[0].distance()),
        ] {
            if let Some(weglide) = weglide {
                let aeroscore = aeroscore / 1000.;
                table += &format!("{route:14}  {weglide:10.2}  {aeroscore:12.2}  {name}\n");
            }
        }
    });
    assert_snapshot!(table);
}

/// Returns the flight back to the first position of the file, with a glide ratio
/// of 40.
fn glide_home(path: &Path) -> FinalGlide {
    let home = fixes(&path.with_extension("igc.gz"))[0];
    FinalGlide::new(home.latitude(), home.longitude(), home.altitude(), 40.).unwrap()
}

fn metadata(path: &Path) -> Metadata {
    toml::from_str(&fs::read_to_string(path).unwrap()).unwrap()
}

/// Returns the distances in meters of the best routes with at most 5 and at most
/// 3 turnpoints.
fn free_distances(fixes: &[Fix]) -> [f64; 2] {
    let routes = RouteSet::FREE_5_TURNPOINTS | RouteSet::FREE_3_TURNPOINTS;
    let mut optimizer = ContestOptimizer::new(routes);
    for &fix in fixes {
        optimizer.push(fix).unwrap();
    }
    let routes = optimizer.solve();
    [routes.free_5_turnpoints, routes.free_3_turnpoints].map(|route| route.unwrap().distance())
}

/// Returns the points of the way home with multiples of 100 m above the arrival
/// altitude, and the home itself.
///
/// The first point is the highest one.
fn finishes(last: Fix, glide: FinalGlide) -> Vec<Fix> {
    let geodesic = Geodesic::wgs84();
    let (latitude, longitude) = (last.latitude(), last.longitude());
    let home = (glide.latitude(), glide.longitude());
    let (length, azimuth, _, _): (f64, f64, f64, f64) =
        geodesic.inverse(latitude, longitude, home.0, home.1);
    let height = f64::from(last.altitude() - glide.arrival_altitude()).max(0.);
    let level_distance = (length - height * glide.glide_ratio()).max(0.);
    let descent = (length - level_distance) / glide.glide_ratio();
    let final_altitude = last.altitude() - descent.ceil() as i32;

    let multiples = final_altitude.div_euclid(100) + 1..=last.altitude().div_euclid(100);
    let altitudes = multiples.rev().map(|multiple| multiple * 100);
    altitudes
        .chain([final_altitude.div_euclid(100) * 100])
        .map(|altitude| {
            let loss = f64::from(last.altitude() - altitude.max(final_altitude));
            let distance = (level_distance + loss * glide.glide_ratio()).min(length);
            let (latitude, longitude) = geodesic.direct(latitude, longitude, azimuth, distance);
            Fix::new(last.time(), latitude, longitude, altitude).unwrap()
        })
        .collect()
}

/// Checks that projected routes obey the 1000 m rule, and that they are not
/// shorter than the real routes of a flight with additional fixes on the way
/// home.
#[track_caller]
fn assert_projected(routes: &ProjectedRoutes, fixes: &[Fix], name: &str) {
    let finishes = finishes(fixes[fixes.len() - 1], routes.glide());
    let expected = free_distances(&[fixes, &finishes].concat());
    let routes = [&routes.free_5_turnpoints, &routes.free_3_turnpoints];
    for (route, expected) in routes.into_iter().zip(expected) {
        let route = route.as_ref().unwrap();
        assert_le!(expected - route.distance(), LARGE_TOLERANCE, "{name}");
        let altitude = |point: &ProjectedPoint| match point {
            ProjectedPoint::Recorded(point) => point.fix.altitude(),
            ProjectedPoint::Glide(point) => point.altitude(),
        };
        let [start, .., finish] = route.points() else {
            panic!("{name}: a route without a finish");
        };
        assert_le!(altitude(start), altitude(finish) + 1000, "{name}");
    }
}

/// Projects the flight that lost more than 17 km because of the 1000 m rule.
#[test]
fn projections_of_a_high_start() {
    let path = Path::new("tests/flights/thermals-1023km.toml");
    let glide = glide_home(path);
    let fixes = section(path, &metadata(path).weglide.unwrap());
    let mut optimizer =
        ContestOptimizer::new(RouteSet::FREE_5_TURNPOINTS | RouteSet::FREE_3_TURNPOINTS);
    let mut table = String::from("  fix  altitude  level km  real km  projected km  finish\n");
    for (i, &fix) in fixes.iter().enumerate() {
        optimizer.push(fix).unwrap();
        if i % 3_600 != 3_599 && i != fixes.len() - 1 {
            continue;
        }
        let routes = optimizer.project(glide);
        assert_projected(&routes, &fixes[..=i], &format!("fix {i}"));

        let real = optimizer.solve().free_5_turnpoints.unwrap().distance() / 1000.;
        let level_distance = routes.level_distance() / 1000.;
        let route = routes.free_5_turnpoints.unwrap();
        let projected = route.distance() / 1000.;
        let finish = match route.points().last().unwrap() {
            ProjectedPoint::Recorded(point) => format!("fix {}", point.index),
            ProjectedPoint::Glide(point) => format!("{} m", point.altitude()),
        };
        let altitude = fix.altitude();
        writeln!(
            table,
            "{i:5}  {altitude:6} m  {level_distance:8.1}  {real:7.2}  {projected:12.2}  {finish}"
        )
        .unwrap();
    }
    assert_snapshot!(table);
}

/// Projects each flight after each fix, and interrupts some of the projections.
fn projections_in_progress(name: &str) {
    let path = &flight_path(name, "toml");
    let glide = glide_home(path);
    let fixes = match metadata(path).weglide {
        Some(weglide) => section(path, &weglide),
        None => fixes(&path.with_extension("igc.gz")),
    };
    let selected = RouteSet::FREE_5_TURNPOINTS | RouteSet::FREE_3_TURNPOINTS;
    let [mut live, mut without_projections] = [0; 2].map(|_| ContestOptimizer::new(selected));
    for (i, &fix) in fixes.iter().enumerate() {
        live.push(fix).unwrap();
        without_projections.push(fix).unwrap();
        without_projections.solve();
        let mut steps = 0..500;
        live.project_while(glide, || i % 10 != 0 || steps.next().is_some());
        if i % 5_000 == 4_999 || i == fixes.len() - 1 {
            let name = format!("{name}: fix {i}");
            let routes = live.project(glide);
            assert_projected(&routes, &fixes[..=i], &name);

            let mut scratch = ContestOptimizer::new(selected);
            for &fix in &fixes[..=i] {
                scratch.push(fix).unwrap();
            }
            assert_projected(&scratch.project(glide), &fixes[..=i], &name);
        }
    }
    // An interrupted search for real routes can select another one of
    // several routes with almost the same length.
    let [live, expected] = [live.solve(), without_projections.solve()];
    let distances = |routes: Routes| {
        [routes.free_5_turnpoints, routes.free_3_turnpoints].map(|route| route.unwrap().distance())
    };
    for (distance, expected) in distances(live).into_iter().zip(distances(expected)) {
        assert_le!((distance - expected).abs(), TOLERANCE, "{name}");
    }
}

/// Returns the distances in meters of the largest triangle and of the longest
/// leg to the turnpoint of an out-and-return.
///
/// These are the better ones of the real routes and the projected ones.
fn closing_distances(optimizer: &mut ContestOptimizer) -> [f64; 2] {
    let closing = optimizer.project_closing();
    let routes = optimizer.solve();
    let triangle = routes.triangle.as_ref().map_or(0., Triangle::distance);
    let route = routes.out_and_return.unwrap();
    let [start, turnpoint] = [route.start(), route.turnpoint()].map(|point| point.fix);
    let (latitude, longitude) = (turnpoint.latitude(), turnpoint.longitude());
    let leg = Geodesic::wgs84().inverse(start.latitude(), start.longitude(), latitude, longitude);
    let projected = [closing.triangle, closing.out_and_return];
    let [perimeter, distance] = projected.map(|route| route.map(|route| route.distance()));
    [
        perimeter.unwrap_or(triangle),
        distance.map_or(leg, |distance| distance / 2.),
    ]
}

/// Projects the closed routes of each flight after each fix, and interrupts some
/// of the projections.
///
/// The expected routes come from a flight without altitude differences. The
/// expected triangle is the one after a finish at the first fix, which permits
/// all triangles. The expected leg is the straight line.
fn closing_routes_in_progress(name: &str) {
    let path = &flight_path(name, "igc.gz");
    let fixes = fixes(path);
    let level = |fix: Fix| Fix::new(0, fix.latitude(), fix.longitude(), 0).unwrap();
    let optimizer = || ContestOptimizer::new(RouteSet::TRIANGLE | RouteSet::OUT_AND_RETURN);
    let [mut live, mut without_projections] = [0; 2].map(|_| optimizer());
    for (i, &fix) in fixes.iter().enumerate() {
        live.push(fix).unwrap();
        without_projections.push(fix).unwrap();
        without_projections.solve();
        let mut steps = 0..i % 30;
        live.project_closing_while(|| steps.next().is_some());
        if i % 2_000 != 1_999 && i != fixes.len() - 1 {
            continue;
        }

        let mut scratch = optimizer();
        let routes = RouteSet::TRIANGLE | RouteSet::STRAIGHT_LINE;
        let mut complete = ContestOptimizer::new(routes);
        for &fix in &fixes[..=i] {
            scratch.push(fix).unwrap();
            complete.push(level(fix)).unwrap();
        }
        let line = complete.solve().straight_line.unwrap().distance();
        complete.push(level(fixes[0])).unwrap();
        let triangle = complete.solve().triangle;
        let expected = triangle.as_ref().map_or(0., Triangle::distance);
        for optimizer in [&mut live, &mut scratch] {
            let [perimeter, leg] = closing_distances(optimizer);
            let difference = (perimeter - expected).abs();
            assert_le!(difference, LARGE_TOLERANCE, "{path:?}: fix {i}");
            assert_le!((leg - line).abs(), TOLERANCE, "{path:?}: fix {i}");
        }
    }
    let [live, expected] = [live.solve(), without_projections.solve()]
        .map(|routes| routes.triangle.as_ref().map_or(0., Triangle::distance));
    assert_le!((live - expected).abs(), LARGE_TOLERANCE, "{path:?}");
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
