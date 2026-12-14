use super::*;
use crate::geodesic::Ellipsoid;
use crate::testing::{Rng, fix, local_flights, traces};
use claims::{assert_ge, assert_le, assert_none, assert_some};

/// The largest permitted difference in meters between the perimeters of two
/// calculations for the same flight.
const TRIANGLE_TOLERANCE: f64 = 1.;

/// Returns a fix near the equator from its offsets in meters.
fn offset(east: f64, north: f64, altitude: i32) -> Fix {
    let longitude = (east / 6_378_137.).to_degrees();
    fix(north / 110_574., longitude, altitude)
}

fn solve(routes: &mut ClosedRoutes) -> usize {
    let mut steps = 0;
    while !routes.is_final() {
        routes.step();
        steps += 1;
    }
    steps
}

fn from_scratch(fixes: &[Fix]) -> ClosedRoutes {
    let mut routes = ClosedRoutes::new(RouteSet::ALL);
    for &fix in fixes {
        routes.push(fix);
    }
    solve(&mut routes);
    routes
}

fn one_fix_at_a_time(fixes: &[Fix]) -> ClosedRoutes {
    let mut routes = ClosedRoutes::new(RouteSet::ALL);
    for &fix in fixes {
        routes.push(fix);
        solve(&mut routes);
    }
    routes
}

const MODES: [fn(&[Fix]) -> ClosedRoutes; 2] = [from_scratch, one_fix_at_a_time];

/// Checks that both routes of the first `n` fixes obey the rules, and returns
/// the perimeter and the length of the outbound leg in meters.
///
/// Interim routes do not need the finish with the shortest return leg.
#[track_caller]
fn assert_valid(routes: &ClosedRoutes, fixes: &[Fix], name: &str) -> [f64; 2] {
    let ellipsoid = Ellipsoid::wgs84();
    let distance = |a: usize, b: usize| ellipsoid.distance(&fixes[a], &fixes[b]);
    let assert_closed = |start: usize, finish: usize| {
        assert_le!(distance(start, finish), 1000., "{name}");
        assert_le!(
            fixes[start].altitude(),
            fixes[finish].altitude() + 1000,
            "{name}"
        );
    };

    let perimeter = routes.triangle().map_or(0., |(perimeter, route)| {
        let [start, a, b, c, finish] = route;
        assert!(
            start <= a && a < b && b < c && c <= finish,
            "{name}: {route:?}"
        );
        assert_closed(start, finish);
        let mut legs = [distance(a, b), distance(b, c), distance(a, c)];
        assert_eq!(perimeter, legs.iter().sum::<f64>(), "{name}");
        legs.sort_unstable_by(f64::total_cmp);
        let [shortest, _, longest] = legs.map(|leg| leg / perimeter);
        let is_large = perimeter >= 500_000. && shortest >= 0.25 && longest <= 0.45;
        assert!(shortest >= 0.28 || is_large, "{name}: {legs:?}");
        perimeter
    });

    let (length, route) = routes.out_and_return();
    let [start, turnpoint, finish] = route;
    assert!(
        start <= turnpoint && turnpoint <= finish,
        "{name}: {route:?}"
    );
    assert_closed(start, finish);
    let [outbound, inbound] = [distance(start, turnpoint), distance(turnpoint, finish)];
    assert_eq!(length, 2. * outbound.max(inbound), "{name}");
    [perimeter, outbound]
}

/// Checks that no other finish has a shorter return leg.
#[track_caller]
fn assert_nearest_finish(routes: &ClosedRoutes, fixes: &[Fix], name: &str) {
    let ellipsoid = Ellipsoid::wgs84();
    let (_, [start, turnpoint, finish]) = routes.out_and_return();
    let [start, turn] = [start, turnpoint].map(|i| fixes[i]);
    let inbound = ellipsoid.distance(&turn, &fixes[finish]);
    for fix in &fixes[turnpoint..] {
        let is_closed =
            ellipsoid.distance(&start, fix) <= 1000. && start.altitude() <= fix.altitude() + 1000;
        if is_closed {
            assert_ge!(ellipsoid.distance(&turn, fix), inbound, "{name}");
        }
    }
}

#[track_caller]
fn assert_same_distances(a: [f64; 2], b: [f64; 2], name: &str) {
    assert_le!((a[0] - b[0]).abs(), TRIANGLE_TOLERANCE, "{name}");
    assert_eq!(a[1], b[1], "{name}");
}

/// Compares a calculation after each fix with calculations from scratch.
fn check(name: &str, fixes: &[Fix]) {
    let mut routes = ClosedRoutes::new(RouteSet::ALL);
    let mut previous = [0.; 2];
    for (i, &fix) in fixes.iter().enumerate() {
        routes.push(fix);
        solve(&mut routes);
        let fixes = &fixes[..=i];
        let distances = assert_valid(&routes, fixes, name);
        assert_nearest_finish(&routes, fixes, name);
        assert_ge!(distances[0], previous[0], "{name}");
        assert_ge!(distances[1], previous[1], "{name}");

        let scratch = from_scratch(fixes);
        assert_nearest_finish(&scratch, fixes, name);
        assert_same_distances(distances, assert_valid(&scratch, fixes, name), name);
        previous = distances;
    }
}

#[test]
fn generated_flights() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 120) {
            check(&name, &fixes);
            check(&name, &traces::with_jumps(&mut rng, &fixes, 30));
        }
    }
}

/// The index, the windows, and the searches of one step must stay correct if
/// fixes arrive before the next step.
#[test]
fn interrupted_calculations() {
    for seed in 0..30 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 200) {
            let mut routes = ClosedRoutes::new(RouteSet::ALL);
            let mut previous = [0.; 2];
            let mut n = 0;
            while n < fixes.len() || !routes.is_final() {
                while n < fixes.len() && (n == 0 || rng.unit() < 0.6) {
                    routes.push(fixes[n]);
                    n += 1;
                }
                for _ in 0..rng.index(50) {
                    if !routes.is_final() {
                        routes.step();
                    }
                }
                let distances = assert_valid(&routes, &fixes[..n], &name);
                assert_ge!(distances[0], previous[0], "{name}");
                assert_ge!(distances[1], previous[1], "{name}");
                previous = distances;
            }
            assert_nearest_finish(&routes, &fixes, &name);
            let scratch = assert_valid(&from_scratch(&fixes), &fixes, &name);
            assert_same_distances(previous, scratch, &name);
        }
    }
}

#[test]
fn turnpoints_at_the_start_and_the_finish() {
    let fixes = [
        offset(0., 0., 0),
        offset(800., 0., 0),
        offset(400., 693., 0),
    ];
    for solve in MODES {
        let routes = solve(&fixes);
        let (perimeter, route) = assert_some!(routes.triangle());
        assert_eq!(route, [0, 0, 1, 2, 2]);
        assert_le!((perimeter - 2400.).abs(), 1.);
        let (_, route) = routes.out_and_return();
        assert!(
            [[0, 1, 1], [0, 2, 2], [1, 2, 2]].contains(&route),
            "{route:?}"
        );
    }
}

#[test]
fn no_triangle_at_one_place() {
    let fixes = [offset(0., 0., 0); 5];
    for solve in MODES {
        let routes = solve(&fixes);
        assert_none!(routes.triangle());
        assert_eq!(routes.out_and_return(), (0., [0; 3]));
    }
}

#[test]
fn closing_distance_and_altitude_loss() {
    for (gap, altitude, is_valid) in [
        (999.999, 1000, true),
        (1000.001, 1000, false),
        (999.999, 1001, false),
    ] {
        let fixes = [
            offset(0., 0., altitude),
            offset(10_000., 0., 500),
            offset(5_000., 8660., 500),
            offset(gap, 0., 0),
        ];
        for solve in MODES {
            let routes = solve(&fixes);
            assert_eq!(routes.triangle().is_some(), is_valid, "{gap} {altitude}");
            let (distance, _) = routes.out_and_return();
            assert_eq!(distance > 19_000., is_valid, "{gap} {altitude}");
        }
    }
}

/// The limits of the 1000 m rule are outside the range of `i32` here.
#[test]
fn extreme_altitudes() {
    let fixes = [
        offset(0., 0., i32::MAX),
        offset(800., 0., i32::MIN),
        offset(400., 693., i32::MAX),
    ];
    for solve in MODES {
        let (_, route) = assert_some!(solve(&fixes).triangle());
        assert_eq!(route, [0, 0, 1, 2, 2]);
    }
}

/// The shortest return leg can give a shorter distance than an older one,
/// because the distance is two times the longer leg.
#[test]
fn later_finish_with_a_shorter_return_leg() {
    let fixes = [
        offset(0., 0., 500),
        offset(10_000., 0., 500),
        offset(-900., 0., 500),
        offset(700., 0., 500),
    ];
    for solve in MODES {
        for (n, finish, expected) in [(3, 2, 21_800.), (4, 3, 20_000.)] {
            let (distance, route) = solve(&fixes[..n]).out_and_return();
            assert_eq!(route, [0, 1, finish]);
            assert_le!((distance - expected).abs(), 0.001);
        }
    }
}

/// The glider is two times at the same turnpoint, and each time gives a
/// different finish.
///
/// The optimizer can return any of the two routes.
#[test]
fn equal_outbound_legs() {
    let fixes = [
        offset(0., 0., 500),
        offset(10_000., 0., 500),
        offset(700., 0., 500),
        offset(10_000., 0., 500),
        offset(-900., 0., 500),
    ];
    for solve in MODES {
        let routes = solve(&fixes);
        let [_, outbound] = assert_valid(&routes, &fixes, "equal outbound legs");
        assert_le!((outbound - 10_000.).abs(), 0.001);
        let (_, route) = routes.out_and_return();
        assert!([[0, 1, 2], [0, 3, 4]].contains(&route), "{route:?}");
    }
}

#[test]
fn starts_with_different_altitudes_at_one_place() {
    let fixes = [
        offset(0., 0., 2001),
        offset(0., 0., 2000),
        offset(20_000., 0., 0),
        offset(500., 0., 1000),
    ];
    for solve in MODES {
        let (_, route) = solve(&fixes).out_and_return();
        assert_eq!(route, [1, 2, 3]);
    }
}

#[test]
fn jump_to_the_other_side_of_the_globe() {
    let fixes = [
        fix(0., 179.999, 200),
        fix(0., 0., 0),
        fix(0., -179.999, 200),
    ];
    let expected = 2. * Ellipsoid::wgs84().distance(&fixes[0], &fixes[1]);
    for solve in MODES {
        assert_eq!(solve(&fixes).out_and_return(), (expected, [0, 1, 2]));
    }
}

/// A search that does not exclude most of these routes needs many millions of
/// steps.
#[test]
fn long_periods_in_one_place() {
    let wait = ("wait", local_flights::wait(3600), 2.);
    let laps = [("150 m", 150.), ("1 km", 1000.), ("5 km", 5000.)]
        .map(|(name, radius)| (name, local_flights::laps(3600, radius), radius));
    for (name, fixes, radius) in [wait].into_iter().chain(laps) {
        let mut live = ClosedRoutes::new(RouteSet::ALL);
        let mut steps = 0;
        for &fix in &fixes {
            live.push(fix);
            steps += solve(&mut live);
        }
        let mut scratch = ClosedRoutes::new(RouteSet::ALL);
        for &fix in &fixes {
            scratch.push(fix);
        }
        let scratch_steps = solve(&mut scratch);
        assert_le!(steps, 1_000_000, "{name}");
        assert_le!(scratch_steps, 30_000, "{name}");
        let [live, scratch] = [&live, &scratch].map(|routes| {
            assert_nearest_finish(routes, &fixes, name);
            assert_valid(routes, &fixes, name)
        });
        assert_same_distances(live, scratch, name);

        // The best routes are an equilateral triangle and a diameter.
        let [perimeter, outbound] = live;
        assert_ge!(perimeter, 0.99 * 27_f64.sqrt() * radius, "{name}");
        assert_ge!(outbound, 0.99 * 2. * radius, "{name}");
    }
}
