use super::*;
use crate::geodesic::Ellipsoid;
use crate::testing::{Rng, fix, local_flights, traces};
use claims::{assert_ge, assert_gt, assert_le, assert_lt};

/// The largest permitted difference in meters between the lengths of two
/// calculations for the same flight.
const TOLERANCE: f64 = 1.;

const TURNPOINTS: [Turnpoints; 2] = [Turnpoints::Two, Turnpoints::Three];

/// Returns a fix at the equator.
fn equator(time: i32, longitude: f64, altitude: i32) -> Fix {
    Fix::new(time, 0., longitude, altitude).unwrap()
}

/// Returns the length of a number of degrees of the equator in meters.
fn degrees(degrees: f64) -> f64 {
    Ellipsoid::wgs84().distance(&fix(0., 0., 0), &fix(0., degrees, 0))
}

#[test]
fn endpoint_bounds_after_splitting() {
    let mut trace = Trace::new();
    for i in 0..17 {
        trace.push(equator(i, f64::from(i * i) / 100., 500));
    }
    let end = 16;
    let mut spans = vec![Candidate::new(&trace, Span { start: 0, len: end }, end)];
    while let Some(candidate) = spans.pop() {
        let span = candidate.span;
        assert_eq!(candidate.from_first, trace.max_distance(span.start, end));
        assert_eq!(candidate.from_last, trace.max_distance(span.last(), end));
        if span.len > 1 {
            spans.extend(candidate.halves(&trace, end));
        }
    }
}

#[test]
fn cached_legs_survive_collisions() {
    let mut trace = Trace::new();
    for i in 0..150 {
        trace.push(equator(i, f64::from(i), 500));
    }
    // More pairs than cache slots. Revisit them in the opposite order.
    for end in (1..150).chain((1..150).rev()) {
        for start in 0..end {
            assert_eq!(
                trace.cached_distance(start, end),
                trace.distance(start, end)
            );
        }
    }
}

/// Returns the number of steps.
fn solve(routes: &mut SpeedRoutes) -> usize {
    let mut steps = 0;
    while !routes.is_final() {
        routes.step();
        steps += 1;
    }
    steps
}

fn from_scratch(fixes: &[Fix]) -> SpeedRoutes {
    let mut routes = SpeedRoutes::new(RouteSet::ALL);
    for &fix in fixes {
        routes.push(fix);
    }
    solve(&mut routes);
    routes
}

fn one_fix_at_a_time(fixes: &[Fix]) -> SpeedRoutes {
    let mut routes = SpeedRoutes::new(RouteSet::ALL);
    for &fix in fixes {
        routes.push(fix);
        solve(&mut routes);
    }
    routes
}

const MODES: [fn(&[Fix]) -> SpeedRoutes; 2] = [from_scratch, one_fix_at_a_time];

/// Returns the length of a route in meters if it obeys all rules.
fn valid_length(trace: &Trace, route: &[usize]) -> Option<f64> {
    let (start, finish) = (route[0], route[route.len() - 1]);
    let is_valid = route.is_sorted()
        && finish < trace.len()
        && trace.time(finish).abs_diff(trace.time(start)) <= 7200
        && trace.altitude(start) <= trace.altitude(finish);
    is_valid.then(|| route.windows(2).map(|w| trace.distance(w[0], w[1])).sum())
}

/// Checks that both routes obey the rules, and returns their lengths in meters.
#[track_caller]
fn assert_valid(routes: &SpeedRoutes, name: &str) -> [f64; 2] {
    let lengths = TURNPOINTS.map(|turnpoints| {
        let (length, route) = routes.longest(turnpoints);
        let route: Vec<_> = route.collect();
        assert_eq!(route.len(), turnpoints.legs() + 1);
        assert_eq!(Some(length), valid_length(&routes.trace, &route), "{name}");
        length
    });
    assert_ge!(lengths[1], lengths[0], "{name}");
    lengths
}

#[track_caller]
fn assert_same_lengths(a: [f64; 2], b: [f64; 2], name: &str) {
    for i in 0..2 {
        assert_le!((a[i] - b[i]).abs(), TOLERANCE, "{name}");
    }
}

/// Checks that no route with one other point is longer than the tolerance
/// permits.
#[track_caller]
fn assert_no_better_point(routes: &SpeedRoutes, name: &str) {
    for turnpoints in TURNPOINTS {
        let (length, route) = routes.longest(turnpoints);
        let route: Vec<_> = route.collect();
        for i in 0..route.len() {
            for fix in 0..routes.trace.len() {
                let mut other = route.clone();
                other[i] = fix;
                let other_length = valid_length(&routes.trace, &other).unwrap_or(0.);
                assert_le!(other_length, length + TOLERANCE, "{name}: {other:?}");
            }
        }
    }
}

/// Gives a flight new times with some repeated times and some gaps.
fn with_times(rng: &mut Rng, fixes: &[Fix]) -> Vec<Fix> {
    let interval = [20, 60, 200][rng.index(3)];
    let mut time = -1000;
    let with_time = |fix: &Fix| {
        time += match rng.index(50) {
            0 => 3600 + rng.index(7200) as i32,
            1..=5 => 0,
            _ => interval,
        };
        Fix::new(time, fix.latitude(), fix.longitude(), fix.altitude()).unwrap()
    };
    fixes.iter().map(with_time).collect()
}

fn generated_flights(seed: u64, n: usize) -> Vec<(String, Vec<Fix>)> {
    let mut rng = Rng::new(seed);
    let mut flights = Vec::new();
    for (name, fixes) in traces::scenarios(seed, n) {
        let interval = 2 + rng.index(n);
        let with_jumps = traces::with_jumps(&mut rng, &fixes, interval);
        flights.push((
            format!("{name} with jumps"),
            with_times(&mut rng, &with_jumps),
        ));
        flights.push((name, with_times(&mut rng, &fixes)));
    }
    flights
}

/// Glides to the east with 30 m/s and a noise of at most 2 m.
fn noisy_glide(start_time: i32, n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let x = i as f64;
            // The sine of a square has no regular period.
            let latitude = 47. + 0.000_018 * (x * x).sin();
            Fix::new(start_time + i as i32, latitude, 8. + 0.000_4 * x, 500).unwrap()
        })
        .collect()
}

#[test]
fn one_fix() {
    let routes = from_scratch(&[equator(0, 8., 500)]);
    assert_eq!(assert_valid(&routes, "one fix"), [0.; 2]);
}

#[test]
fn limits_are_valid() {
    // The start and the finish have the same altitude and a difference of
    // exactly two hours. Two of the turnpoints have the same time.
    let mut fixes = vec![
        equator(0, 0., 20),
        equator(1, 1., 90),
        equator(1, 0., 90),
        equator(2, 1., 90),
        equator(7200, 0., 20),
    ];
    for solve in MODES {
        let [two, three] = assert_valid(&solve(&fixes), "limits");
        assert_le!((two - 3. * degrees(1.)).abs(), 1e-6);
        assert_le!((three - 4. * degrees(1.)).abs(), 1e-6);
    }

    // This fix is more than two hours after all others.
    fixes.push(equator(14_401, 170., 100));
    for solve in MODES {
        let routes = solve(&fixes);
        let (_, route) = routes.longest(Turnpoints::Three);
        assert_eq!(route.collect::<Vec<_>>(), [0, 1, 2, 3, 4]);
    }
}

#[test]
fn one_meter_too_low_and_one_second_too_late() {
    let fixes = [
        equator(1, -1., 0),
        equator(7201, 1., -1),
        equator(7202, 2., 0),
    ];
    for solve in MODES {
        let lengths = assert_valid(&solve(&fixes), "invalid starts");
        assert_le!((lengths[0] - degrees(1.)).abs(), 1e-6);
        assert_le!((lengths[1] - degrees(1.)).abs(), 1e-6);
    }
}

#[test]
fn smallest_and_largest_times_and_altitudes() {
    let fixes = [
        equator(i32::MIN, 0., i32::MIN),
        equator(i32::MIN + 7200, 1., i32::MAX),
        equator(i32::MAX, 5., i32::MAX),
    ];
    for solve in MODES {
        let lengths = assert_valid(&solve(&fixes), "extreme values");
        assert_le!((lengths[0] - degrees(1.)).abs(), 1e-6);
    }
}

/// The finish is the first one that is not below the start.
#[test]
fn one_climb_makes_many_starts_valid() {
    let mut fixes: Vec<_> = (0..2000)
        .map(|i| equator(i, 0.000_3 * f64::from(i), 3000 - i))
        .collect();
    assert_eq!(assert_valid(&one_fix_at_a_time(&fixes), "glide"), [0.; 2]);
    fixes.push(equator(2000, 0.6, 3000));
    for solve in MODES {
        let [_, three] = assert_valid(&solve(&fixes), "climb");
        assert_ge!(three, degrees(0.6) - TOLERANCE);
    }
}

#[test]
fn generated_flights_in_progress() {
    for seed in 0..20 {
        for (name, fixes) in generated_flights(seed, 300) {
            let mut routes = SpeedRoutes::new(RouteSet::ALL);
            let mut previous = [0.; 2];
            for (i, &fix) in fixes.iter().enumerate() {
                routes.push(fix);
                solve(&mut routes);
                let lengths = assert_valid(&routes, &name);
                assert_ge!(lengths[0], previous[0], "{name}");
                assert_ge!(lengths[1], previous[1], "{name}");
                previous = lengths;
                if i % 50 == 49 {
                    assert_no_better_point(&routes, &name);
                    let scratch = assert_valid(&from_scratch(&fixes[..=i]), &name);
                    assert_same_lengths(lengths, scratch, &name);
                }
            }
        }
    }
}

/// Interrupts the calculation after a random number of steps, also inside the
/// search for one finish, and adds fixes.
#[test]
fn interrupted_calculations() {
    for seed in 0..20 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in generated_flights(seed, 300) {
            let mut routes = SpeedRoutes::new(RouteSet::ALL);
            let mut previous = [0.; 2];
            for chunk in fixes.chunks(1 + rng.index(100)) {
                for &fix in chunk {
                    routes.push(fix);
                }
                for _ in 0..rng.index(400) {
                    if !routes.is_final() {
                        routes.step();
                    }
                }
                let lengths = assert_valid(&routes, &name);
                assert_ge!(lengths[0], previous[0], "{name}");
                assert_ge!(lengths[1], previous[1], "{name}");
                previous = lengths;
            }
            solve(&mut routes);
            let scratch = assert_valid(&from_scratch(&fixes), &name);
            assert_same_lengths(assert_valid(&routes, &name), scratch, &name);
        }
    }
}

/// The lengths for the complete window come from a different algorithm that is
/// not part of this repository.
#[test]
fn noisy_glide_after_a_time_gap() {
    const LENGTHS: [f64; 2] = [219_039.941, 219_040.550];

    let mut fixes = local_flights::wait(2048);
    fixes.extend(noisy_glide(10_000, 7201));
    for solve in MODES {
        let lengths = assert_valid(&solve(&fixes), "noisy glide");
        assert_same_lengths(lengths, LENGTHS, "noisy glide");
    }
}

/// When the window moves along a noisy straight line, one finish needs a long
/// calculation. Each part of it must be short.
#[test]
fn interruption_inside_one_finish() {
    let fixes = noisy_glide(0, 7210);
    let mut routes = one_fix_at_a_time(&fixes[..7205]);
    let previous = assert_valid(&routes, "complete window");

    routes.push(fixes[7205]);
    for _ in 0..5_000 {
        routes.step();
    }
    assert_eq!(routes.searches[0].end, 7205);
    let interim = assert_valid(&routes, "interruption");
    assert_ge!(interim[0], previous[0]);

    for &fix in &fixes[7206..] {
        routes.push(fix);
    }
    solve(&mut routes);
    let lengths = assert_valid(&routes, "continued calculation");
    let scratch = assert_valid(&from_scratch(&fixes), "from scratch");
    assert_same_lengths(lengths, scratch, "noisy glide");
}

/// The number of steps must not increase without limit if a flight stays in one
/// place for hours.
#[test]
fn long_waits_and_circles() {
    let wait = ("wait", local_flights::wait(20_000), 4);
    let laps = [("laps 1 km", 1_000.), ("laps 10 km", 10_000.)]
        .map(|(name, radius)| (name, local_flights::laps(20_000, radius), 200));
    for (name, fixes, max_steps) in [wait].into_iter().chain(laps) {
        let mut routes = SpeedRoutes::new(RouteSet::ALL);
        let mut steps = 0;
        for &fix in &fixes {
            routes.push(fix);
            steps += solve(&mut routes);
        }
        assert_le!(steps, max_steps * fixes.len(), "{name}");
        let scratch = assert_valid(&from_scratch(&fixes), name);
        assert_same_lengths(assert_valid(&routes, name), scratch, name);
        assert_gt!(scratch[0], 0., "{name}");
    }
}

/// Returns the greatest distance in meters from each fix before `finish` to a fix
/// between `start` and itself, and the index of that fix.
///
/// The first item is for `start`.
fn farthest_fixes(trace: &Trace, start: usize, finish: usize) -> Vec<(f64, usize)> {
    (start..finish)
        .map(|next| {
            let distances = (start..=next).map(|fix| (trace.distance(fix, next), fix));
            distances.max_by(|a, b| a.0.total_cmp(&b.0)).unwrap()
        })
        .collect()
}

#[test]
fn sample_bounds_after_moving_the_window() {
    let mut trace = Trace::new();
    for i in 0..400 {
        trace.push(equator(i, f64::from(i) / 100., 500));
    }
    let mut samples = Samples::default();
    for (start, finish) in [(0, 100), (1, 200), (24, 200), (24, 300), (140, 399)] {
        let mut fresh = Samples::default();
        while !fresh.prepare(&trace, start, finish) {}
        while !samples.prepare(&trace, start, finish) {}
        for end in start..finish {
            for legs in 1..=PREFIX_LEGS {
                assert_eq!(
                    samples.upper_bound(&trace, end, legs),
                    fresh.upper_bound(&trace, end, legs)
                );
            }
        }
    }
}

#[test]
fn samples_bound_the_prefixes() {
    for seed in 0..10 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in generated_flights(seed, 400) {
            let mut trace = Trace::new();
            for fix in fixes {
                trace.push(fix);
            }
            let mut samples = Samples::default();
            for _ in 0..5 {
                let finish = 1 + rng.index(trace.len() - 1);
                let start = rng.index(finish);
                while !samples.prepare(&trace, start, finish) {}
                let farthest = farthest_fixes(&trace, start, finish);
                for end in start..finish {
                    // A long prefix uses the farthest fix for each leg, from the
                    // last leg to the first one.
                    let (mut length, mut next) = (0., end);
                    for legs in 1..=PREFIX_LEGS {
                        let (distance, fix) = farthest[next - start];
                        length += distance;
                        next = fix;
                        let bound = samples.upper_bound(&trace, end, legs);
                        assert_le!(length, bound, "{name}: {start} {end} {legs}");
                    }
                }
            }
        }
    }
}

#[test]
fn summaries_of_spans() {
    for (name, fixes) in generated_flights(3, 200) {
        let mut trace = Trace::new();
        for fix in fixes {
            trace.push(fix);
        }
        let n = trace.len();
        for span in (0..n).flat_map(|i| Span::containing(i, n)) {
            let fixes = span.start..=span.last();
            for fix in fixes.clone() {
                let chord = trace.deviation_from_line(span.start, span.last(), fix);
                assert_le!(chord, trace.deviation(span) + 1e-6, "{name}");
            }
            let lowest = fixes.map(|fix| trace.altitude(fix)).min();
            assert_eq!(Some(trace.lowest_altitude(span)), lowest, "{name}");
        }
        for first in 0..n {
            let ceiling = trace.altitude(n - 1);
            let expected = (first..n).find(|&fix| trace.altitude(fix) <= ceiling);
            let start = trace.first_valid_start(first, n - 1, ceiling);
            assert_eq!(Some(start), expected, "{name}");
        }
    }
}

/// A jump of more than 2,000 km makes the charges of the old samples too low.
#[test]
fn samples_after_a_jump_over_the_whole_globe() {
    let mut routes = one_fix_at_a_time(&noisy_glide(0, 500));
    let bound = |routes: &SpeedRoutes| routes.samples.upper_bound(&routes.trace, 400, 1);
    assert_lt!(bound(&routes), f64::INFINITY);
    routes.push(equator(500, 100., 500));
    assert_eq!(bound(&routes), f64::INFINITY);
}

/// After many long distances, the track has a spacing of 1/8192 m between two
/// `f64` values. Without a correction, the sum rounds each short step down.
#[test]
fn track_after_many_jumps_over_the_whole_globe() {
    const STEP: f64 = 115. / 8192. + 0.000_06;

    let mut trace = Trace::new();
    for i in 0..28_000 {
        trace.push(equator(i, 179.99 * f64::from(i % 2), 500));
    }
    for i in 0..7_200 {
        let meters = STEP * f64::from(i);
        let longitude = (meters / 6_378_137.).to_degrees();
        trace.push(equator(28_000 + i, longitude, 500));
    }
    let [from, to] = [28_000, trace.len() - 1];
    assert_ge!(trace.track(from, to), trace.distance(from, to));
}
