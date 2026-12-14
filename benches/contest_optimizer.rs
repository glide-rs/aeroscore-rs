//! Measures the time to find the best routes of complete flights.
//!
//! Each flight has five benchmarks:
//!
//! - *from scratch*: one calculation after the last fix
//! - *one fix at a time*: a calculation after each fix, as during a flight
//! - *without speed routes*: the same, but the optimizer does not look for the
//!   speed routes
//! - *with projections*: a projection of the free distance routes after each fix,
//!   without all other routes
//! - *with closing routes*: a projection of the closed routes after each fix,
//!   without all other routes
//!
//! All benchmarks together need approximately 20 minutes. A filter selects some
//! of them:
//!
//! ```text
//! cargo bench --bench contest_optimizer -- zigzag
//! cargo bench --bench contest_optimizer -- "from scratch"
//! ```
//!
//! Criterion compares each result with the previous run. It also warns that it
//! needs more than 5 seconds for a slow flight. This warning is expected.

use aeroscore::{
    ClosingRoutes, ContestOptimizer, FinalGlide, Fix, ProjectedRoutes, RouteSet, Routes,
};
use criterion::{Criterion, criterion_group, criterion_main};
use std::path::Path;

#[path = "../tests/common/mod.rs"]
mod common;
#[path = "../src/testing/local_flights.rs"]
mod local_flights;
#[path = "../src/testing/near_ties.rs"]
mod near_ties;

/// Typical flights, the longest flights, and the flights that need the most
/// time.
const RECORDED_FLIGHTS: [&str; 7] = [
    "local-40km",
    "altitude-rule-592km",
    "altitude-rule-709km",
    "thermals-1023km",
    "altitude-rule-1605km",
    "wave-2885km",
    "gps-jump-6277km",
];

/// Glides with an irregular track, and with a wave in the altitude.
///
/// The fixes are at most 2 m away from a straight line.
fn glide(n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let x = i as f64;
            // The sine of a square has no regular period.
            let latitude = 47. + 0.000_018 * (x * x).sin();
            let altitude = 3000. - 0.75 * x + 400. * (x / 233.).cos();
            Fix::new(i as i32, latitude, 8. + 0.000_4 * x, altitude as i32).unwrap()
        })
        .collect()
}

fn from_scratch(fixes: &[Fix]) -> Routes {
    let mut optimizer = ContestOptimizer::all();
    for &fix in fixes {
        optimizer.push(fix).unwrap();
    }
    optimizer.solve()
}

fn one_fix_at_a_time(mut optimizer: ContestOptimizer, fixes: &[Fix]) -> Routes {
    for &fix in fixes {
        optimizer.push(fix).unwrap();
        optimizer.solve();
    }
    optimizer.solve()
}

/// Projects the flight back to its first position after each fix, with a glide
/// ratio of 40.
fn with_projections(fixes: &[Fix]) -> Option<ProjectedRoutes> {
    let home = fixes[0];
    let (latitude, longitude) = (home.latitude(), home.longitude());
    let glide = FinalGlide::new(latitude, longitude, home.altitude(), 40.).unwrap();
    let routes = RouteSet::FREE_5_TURNPOINTS | RouteSet::FREE_3_TURNPOINTS;
    let mut optimizer = ContestOptimizer::new(routes);
    let mut projected = None;
    for &fix in fixes {
        optimizer.push(fix).unwrap();
        projected = Some(optimizer.project(glide));
    }
    projected
}

fn with_closing_routes(fixes: &[Fix]) -> ClosingRoutes {
    let routes = RouteSet::TRIANGLE | RouteSet::OUT_AND_RETURN;
    let mut optimizer = ContestOptimizer::new(routes);
    for &fix in fixes {
        optimizer.push(fix).unwrap();
        optimizer.project_closing();
    }
    optimizer.project_closing()
}

fn measure(c: &mut Criterion, name: &str, fixes: &[Fix]) {
    let mut group = c.benchmark_group(name);
    // A slow flight needs some seconds for each sample.
    group.sample_size(10);
    group.bench_function("from scratch", |b| b.iter(|| from_scratch(fixes)));
    group.bench_function("one fix at a time", |b| {
        b.iter(|| one_fix_at_a_time(ContestOptimizer::all(), fixes));
    });
    let without_speed = RouteSet::WEGLIDE | RouteSet::DMST_FREE | RouteSet::OLC_PLUS;
    group.bench_function("without speed routes", |b| {
        b.iter(|| one_fix_at_a_time(ContestOptimizer::new(without_speed), fixes));
    });
    group.bench_function("with projections", |b| b.iter(|| with_projections(fixes)));
    group.bench_function("with closing routes", |b| {
        b.iter(|| with_closing_routes(fixes))
    });
    group.finish();
}

fn recorded_flights(c: &mut Criterion) {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/flights");
    for name in RECORDED_FLIGHTS {
        let fixes = common::fixes(&directory.join(format!("{name}.igc.gz")));
        measure(c, name, &fixes);
    }
}

/// Measures generated flights with many routes of almost the same length.
///
/// They have only 2,000 fixes, because longer ones can need minutes.
fn near_ties(c: &mut Criterion) {
    measure(c, "near-tie glide", &glide(2_000));
    measure(c, "near-tie wave", &near_ties::wave(2_000));
    measure(c, "near-tie zigzag", &near_ties::zigzag(2_000, 1_500));
}

/// Measures one hour on the ground and one hour of repeated circles.
fn local_flights(c: &mut Criterion) {
    measure(c, "local wait", &local_flights::wait(3_600));
    for radius in [150, 1_000, 5_000] {
        let fixes = local_flights::laps(3_600, f64::from(radius));
        measure(c, &format!("local laps {radius} m"), &fixes);
    }
}

criterion_group!(benches, recorded_flights, near_ties, local_flights);
criterion_main!(benches);
