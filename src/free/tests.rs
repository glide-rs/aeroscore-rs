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
    let oracle = Oracle::new(fixes);
    let mut live = FreeDistance::new();
    let mut complete = FreeDistance::new();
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
/// The complete spans then get new interpolation errors.
#[test]
fn far_fix_after_a_solution() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        for (name, mut fixes) in traces::scenarios(seed, 64) {
            let mut live = FreeDistance::new();
            for &fix in &fixes {
                live.push(fix);
                solve(&mut live);
            }
            let start = fixes[0];
            fixes.push(fix(-start.latitude(), rng.range(-180., 180.), 500));
            live.push(fixes[64]);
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
