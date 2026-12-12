use super::rows::Tuning;
use super::*;
use crate::geodesic::Ellipsoid;
use crate::testing::oracle::Oracle;
use crate::testing::{Rng, fix, traces};
use claims::assert_le;

/// The largest permitted error in meters.
///
/// The searches can lose 2.8 mm, and jumps over the globe add rounding errors.
const TOLERANCE: f64 = 0.005;

/// Checks both routes against the rules and the brute-force solver.
#[track_caller]
fn assert_longest(optimizer: &FreeDistance, oracle: &Oracle, name: &str) {
    let fixes = optimizer.fixes();
    for turnpoints in [Turnpoints::Five, Turnpoints::Three] {
        let length = assert_valid(optimizer, turnpoints);
        let expected = oracle.longest_length(fixes.len(), turnpoints.legs());
        assert_le!(
            (length - expected).abs(),
            TOLERANCE,
            "{name}: {turnpoints:?} turnpoints after {} fixes",
            fixes.len()
        );
    }
}

/// Checks that a route obeys all rules, and returns its length in meters.
#[track_caller]
fn assert_valid(optimizer: &FreeDistance, turnpoints: Turnpoints) -> f64 {
    let fixes = optimizer.fixes();
    let (length, route) = optimizer.longest(turnpoints);
    let route: Vec<_> = route.collect();
    assert_eq!(route.len(), turnpoints.legs() + 1);
    assert!(route.is_sorted(), "{route:?}");

    let [start, finish] = [route[0], route[route.len() - 1]].map(|i| fixes[i].altitude());
    assert!(start < finish + 1000, "{route:?}");

    let ellipsoid = Ellipsoid::wgs84();
    let sum: f64 = route
        .windows(2)
        .map(|leg| ellipsoid.distance(&fixes[leg[0]], &fixes[leg[1]]))
        .sum();
    assert_le!((sum - length).abs(), 1e-6);
    length
}

fn solve(optimizer: &mut FreeDistance) {
    while !optimizer.is_final() {
        optimizer.step();
    }
}

/// Checks the routes after each fix, and after one calculation for the complete
/// flight.
fn check(name: &str, fixes: &[Fix]) {
    check_with_tuning(name, fixes, Tuning::default);
}

fn check_with_tuning(name: &str, fixes: &[Fix], tuning: fn() -> Tuning) {
    let oracle = Oracle::new(fixes);
    let [mut live, mut complete] = [0; 2].map(|_| {
        let mut optimizer = FreeDistance::new();
        optimizer.rows.tuning = tuning();
        optimizer
    });
    for &fix in fixes {
        live.push(fix);
        solve(&mut live);
        assert_longest(&live, &oracle, name);
        complete.push(fix);
    }
    solve(&mut complete);
    assert_longest(&complete, &oracle, name);
}

#[test]
fn generated_flights() {
    for seed in 0..20 {
        for (name, fixes) in traces::scenarios(seed, 40) {
            check(&name, &fixes);
        }
    }
}

#[test]
fn jumps_over_the_whole_globe() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 40) {
            let interval = 2 + rng.index(30);
            check(&name, &traces::with_jumps(&mut rng, &fixes, interval));
        }
    }
}

/// The first fix on the other side of the globe needs a larger slope limit.
///
/// The complete spans then get new interpolation errors, and the rows are
/// removed.
#[test]
fn far_fix_after_a_solution() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        for (name, mut fixes) in traces::scenarios(seed, 64) {
            let mut live = FreeDistance::new();
            live.rows.tuning.searches = 0;
            for &fix in &fixes {
                live.push(fix);
                solve(&mut live);
            }
            let start = fixes[0];
            let longitude = start.longitude() + rng.range(120., 240.);
            let longitude = (longitude + 180.).rem_euclid(360.) - 180.;
            fixes.push(fix(-start.latitude(), longitude, 500));
            live.push(fixes[64]);
            assert!(live.rows.strides().is_empty());
            solve(&mut live);
            assert_longest(&live, &Oracle::new(&fixes), &name);

            let mut complete = FreeDistance::new();
            for &fix in &fixes {
                complete.push(fix);
            }
            solve(&mut complete);
            for (a, b) in live.summaries.iter().zip(&complete.summaries) {
                for (a, b) in a.error.iter().zip(b.error) {
                    assert_le!((a - b).abs(), TOLERANCE, "{name}");
                }
            }
        }
    }
}

/// Limits for which short flights use rows with the strides 1, 4, and 8.
///
/// With the default limits, short flights use rows less often and only with
/// stride 1. The first three limits calculate a row for each finish that needs
/// a search with a ceiling. The last one calculates it after one search for a
/// prefix.
const ROW_TUNINGS: [fn() -> Tuning; 4] = [
    || Tuning {
        searches: 0,
        medium: usize::MAX,
        long: usize::MAX,
    },
    || Tuning {
        searches: 0,
        medium: 0,
        long: usize::MAX,
    },
    || Tuning {
        searches: 0,
        medium: 0,
        long: 0,
    },
    || Tuning {
        searches: 1,
        medium: 9,
        long: 20,
    },
];

#[test]
fn rows_on_generated_flights() {
    for seed in 0..10 {
        for (name, fixes) in traces::scenarios(seed, 60) {
            for tuning in ROW_TUNINGS {
                check_with_tuning(&name, &fixes, tuning);
            }
        }
    }
}

#[test]
fn rows_with_jumps_over_the_whole_globe() {
    for seed in 0..10 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 60) {
            let interval = 2 + rng.index(60);
            let fixes = traces::with_jumps(&mut rng, &fixes, interval);
            for tuning in ROW_TUNINGS {
                check_with_tuning(&name, &fixes, tuning);
            }
        }
    }
}

/// Uses the default limits on flights that are long enough for a stride above
/// 1.
#[test]
fn rows_on_long_flights_with_jumps() {
    for (seed, n, descent, strides) in [
        (1, 12_000, 1300, [4].into()),
        (2, 20_000, 1200, [4, 8].into()),
    ] {
        let fixes = traces::long_descent_with_jumps(seed, n, descent);
        let mut optimizer = FreeDistance::new();
        for &fix in &fixes {
            optimizer.push(fix);
        }
        solve(&mut optimizer);
        assert_longest(&optimizer, &Oracle::new(&fixes), &format!("{n} fixes"));
        assert_eq!(optimizer.rows.strides(), strides);
    }
}

/// A bound that is too weak does not change the result, but the calculation
/// needs many more steps.
#[test]
fn bounds_limit_the_work() {
    for (name, fixes, steps_per_fix) in [
        ("wait", traces::wait(54_000), 2),
        ("straight glide", traces::straight_glide(54_000), 2),
        ("wave", traces::wave(2_500), 6_000),
        ("zigzag", traces::zigzag(2_500), 200),
    ] {
        let mut optimizer = FreeDistance::new();
        let mut steps = 0;
        for &fix in &fixes {
            optimizer.push(fix);
            while !optimizer.is_final() {
                optimizer.step();
                steps += 1;
            }
        }
        assert_le!(steps / fixes.len(), steps_per_fix, "{name}");
    }
}
