use super::rows::Tuning;
use super::*;
use crate::geodesic::Ellipsoid;
use crate::testing::oracle::Oracle;
use crate::testing::{Rng, fix, near_ties, traces, wrap_longitude};
use claims::{assert_ge, assert_le, assert_lt};

/// The largest permitted error in meters.
///
/// The searches can lose 2.8 mm, and jumps over the globe add rounding errors.
const TOLERANCE: f64 = 0.005;

/// The largest permitted error of the straight line in meters.
///
/// The searches for one leg can lose 0.8 mm.
const LINE_TOLERANCE: f64 = 2. * SEARCH_TOLERANCE + 1e-6;

/// Checks both routes against the rules and the brute-force solver.
#[track_caller]
fn assert_longest(optimizer: &FreeDistance, oracle: &Oracle, name: &str) {
    let n = optimizer.trace.fixes().len();
    for turnpoints in [Turnpoints::Five, Turnpoints::Three] {
        let length = assert_valid(optimizer, turnpoints);
        let expected = oracle.longest_length(n, turnpoints.legs());
        assert_le!(
            (length - expected).abs(),
            TOLERANCE,
            "{name}: {turnpoints:?} turnpoints after {n} fixes"
        );
    }
}

/// Checks that a route obeys all rules, and returns its length in meters.
#[track_caller]
fn assert_valid(optimizer: &FreeDistance, turnpoints: Turnpoints) -> f64 {
    let fixes = optimizer.trace.fixes();
    let (length, route) = optimizer.longest(turnpoints);
    let route: Vec<_> = route.collect();
    assert_eq!(route.len(), turnpoints.legs() + 1);
    assert!(route.is_sorted(), "{route:?}");

    let [start, finish] = [route[0], route[route.len() - 1]].map(|i| fixes[i].altitude());
    assert!(start <= finish + 1000, "{route:?}");

    let ellipsoid = Ellipsoid::wgs84();
    let sum: f64 = route
        .windows(2)
        .map(|leg| ellipsoid.distance(&fixes[leg[0]], &fixes[leg[1]]))
        .sum();
    assert_le!((sum - length).abs(), 1e-6);
    length
}

/// Checks the straight line and the OLC Distance, and returns their lengths in
/// meters.
#[track_caller]
fn assert_valid_lines(optimizer: &FreeDistance) -> [f64; 2] {
    let fixes = optimizer.trace.fixes();
    let ellipsoid = Ellipsoid::wgs84();
    let assert_length = |(length, [start, finish]): (f64, [usize; 2])| {
        let distance = ellipsoid.distance(&fixes[start], &fixes[finish]);
        assert_le!((distance - length).abs(), 1e-6);
        length
    };

    let olc_distance = optimizer.olc_distance();
    assert_eq!(olc_distance.1[0], 0);
    let olc_length = assert_length(olc_distance);
    let Some(straight_line) = optimizer.straight_line() else {
        return [0., olc_length];
    };
    let (_, [start, finish]) = straight_line;
    assert_lt!(start, finish);
    let straight_length = assert_length(straight_line);
    let [start, finish] = [start, finish].map(|i| fixes[i].altitude());
    assert!(start <= finish + 1000);
    [straight_length, olc_length]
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
        let mut optimizer = FreeDistance::new(RouteSet::ALL);
        optimizer.rows.tuning = tuning();
        optimizer
    });
    for &fix in fixes {
        live.push(fix);
        solve(&mut live);
        assert_longest(&live, &oracle, name);
        let [length, _] = assert_valid_lines(&live);
        let expected = oracle.longest_length(live.trace.len(), 1);
        assert_le!((length - expected).abs(), LINE_TOLERANCE, "{name}");
        complete.push(fix);
    }
    solve(&mut complete);
    assert_longest(&complete, &oracle, name);
    assert_same_lines(&live, &complete, name);
}

/// Compares the lines of two complete calculations for the same flight.
#[track_caller]
fn assert_same_lines(a: &FreeDistance, b: &FreeDistance, name: &str) {
    let [a, b] = [a, b].map(assert_valid_lines);
    assert_le!((a[0] - b[0]).abs(), LINE_TOLERANCE, "{name}");
    assert_eq!(a[1], b[1], "{name}");
}

/// Interrupts the calculation after a random number of steps, and adds fixes.
#[test]
fn interrupted_lines() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 60) {
            let fixes = traces::with_jumps(&mut rng, &fixes, 20);
            let mut optimizer = FreeDistance::new(RouteSet::ALL);
            let mut previous = [0.; 2];
            let mut rest = fixes.iter();
            while !rest.as_slice().is_empty() || !optimizer.is_final() {
                for &fix in rest.by_ref().take(1 + rng.index(3)) {
                    optimizer.push(fix);
                }
                for _ in 0..rng.index(60) {
                    optimizer.step();
                }
                let lengths = assert_valid_lines(&optimizer);
                for (length, previous) in lengths.iter().zip(previous) {
                    assert_ge!(*length, previous, "{name}");
                }
                previous = lengths;
            }

            let mut complete = FreeDistance::new(RouteSet::ALL);
            for &fix in &fixes {
                complete.push(fix);
            }
            solve(&mut complete);
            assert_same_lines(&optimizer, &complete, &name);
        }
    }
}

/// Each new fix makes the line longer by less than the search tolerance.
#[test]
fn small_improvements_of_the_straight_line() {
    let mut optimizer = FreeDistance::new(RouteSet::ALL);
    let fixes = [(0., 10.), (0., 0.)].map(|(lat, lon)| fix(lat, lon, 500));
    for fix in fixes {
        optimizer.push(fix);
    }
    for i in 0..5_000 {
        let finish = fix(0., 20. + f64::from(i) * 1e-9, 500);
        optimizer.push(finish);
        solve(&mut optimizer);
        let [length, _] = assert_valid_lines(&optimizer);
        let expected = Ellipsoid::wgs84().distance(&fixes[1], &finish);
        assert_le!((length - expected).abs(), LINE_TOLERANCE);
    }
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
            let mut live = FreeDistance::new(RouteSet::ALL);
            live.rows.tuning.searches = 0;
            for &fix in &fixes {
                live.push(fix);
                solve(&mut live);
            }
            let start = fixes[0];
            let longitude = start.longitude() + rng.range(120., 240.);
            fixes.push(fix(-start.latitude(), wrap_longitude(longitude), 500));
            live.push(fixes[64]);
            assert!(live.rows.strides().is_empty());
            solve(&mut live);
            assert_longest(&live, &Oracle::new(&fixes), &name);

            let mut complete = FreeDistance::new(RouteSet::ALL);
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
        (2, 20_000, 1260, [4, 8].into()),
    ] {
        let fixes = traces::long_descent_with_jumps(seed, n, descent);
        let mut optimizer = FreeDistance::new(RouteSet::ALL);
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
        ("wave", near_ties::wave(2_500), 6_000),
        ("zigzag", near_ties::zigzag(2_500, 625), 200),
    ] {
        let mut optimizer = FreeDistance::new(RouteSet::ALL);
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
