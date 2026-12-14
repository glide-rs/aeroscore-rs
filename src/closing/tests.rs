use super::*;
use crate::geodesic::Ellipsoid;
use crate::testing::{Rng, fix, local_flights, traces};
use crate::{ContestOptimizer, Fix, RouteSet, Routes, Solution};
use claims::{assert_ge, assert_le, assert_matches, assert_none, assert_some};

/// The largest permitted difference in meters between two perimeters.
const TRIANGLE_TOLERANCE: f64 = 1.;

/// The largest difference in meters between two searches for the same leg.
const LEG_TOLERANCE: f64 = 0.005;

fn closed_routes() -> RouteSet {
    RouteSet::TRIANGLE | RouteSet::OUT_AND_RETURN
}

fn optimizer(selected: RouteSet, fixes: &[Fix]) -> ContestOptimizer {
    let mut optimizer = ContestOptimizer::new(selected);
    for &fix in fixes {
        optimizer.push(fix).unwrap();
    }
    optimizer
}

fn project(fixes: &[Fix]) -> ClosingRoutes {
    optimizer(closed_routes(), fixes).project_closing()
}

/// Returns the real routes after the flight to a place.
fn solve_with_finish(fixes: &[Fix], place: Fix, altitude: i32) -> Routes {
    let time = fixes[fixes.len() - 1].time();
    let finish = Fix::new(time, place.latitude(), place.longitude(), altitude).unwrap();
    optimizer(closed_routes(), &[fixes, &[finish]].concat()).solve()
}

fn perimeter(routes: &Routes) -> f64 {
    let triangle = routes.triangle.as_ref();
    triangle.map_or(0., |triangle| triangle.distance())
}

/// Returns the length in meters of the leg from the start to the turnpoint.
fn outbound(routes: &Routes) -> f64 {
    let route = routes.out_and_return.as_ref().unwrap();
    Ellipsoid::wgs84().distance(&route.start().fix, &route.turnpoint().fix)
}

fn indices(route: &ClosingRoute) -> Vec<usize> {
    let points = [&[route.start()], route.turnpoints()].concat();
    points.iter().map(|point| point.index).collect()
}

/// Returns the perimeter of the triangle and the length of the leg from the
/// start to the turnpoint in meters, for the better one of the real route and
/// the projection.
fn distances(closing: &ClosingRoutes, real: &Routes) -> [f64; 2] {
    let triangle = closing.triangle.as_ref().map(ClosingRoute::distance);
    let out_and_return = closing.out_and_return.as_ref().map(ClosingRoute::distance);
    [
        triangle.unwrap_or_else(|| perimeter(real)),
        out_and_return.map_or_else(|| outbound(real), |distance| distance / 2.),
    ]
}

#[track_caller]
fn assert_same_distances(a: [f64; 2], b: [f64; 2], name: &str) {
    assert_le!((a[0] - b[0]).abs(), TRIANGLE_TOLERANCE, "{name}");
    assert_le!((a[1] - b[1]).abs(), LEG_TOLERANCE, "{name}");
}

/// Checks the routes, also with real routes after the flight to their start.
#[track_caller]
fn assert_valid(closing: &ClosingRoutes, fixes: &[Fix], name: &str) {
    let ellipsoid = Ellipsoid::wgs84();
    let last = fixes[fixes.len() - 1];
    let real = optimizer(closed_routes(), fixes).solve();

    for route in [&closing.triangle, &closing.out_and_return] {
        let Some(route) = route else { continue };
        let start = route.start();
        for point in [&[start], route.turnpoints()].concat() {
            assert_eq!(point.fix, fixes[point.index], "{name}");
        }
        assert!(indices(route).is_sorted(), "{name}");
        let (distance, bearing) = (route.distance_to_start(), route.bearing_to_start());
        let end = ellipsoid.destination(&last, bearing, distance, 0);
        assert_le!(ellipsoid.distance(&end, &start.fix), 1e-6, "{name}");
        assert!((0. ..=360.).contains(&bearing), "{name}");
        assert_eq!(route.min_finish_altitude(), start.fix.altitude() - 1000);
    }

    if let Some(route) = &closing.triangle {
        assert_ge!(route.distance(), perimeter(&real), "{name}");
        let start = route.start();
        let rank = |fix: &Fix| (ellipsoid.distance(&last, fix), fix.altitude());
        let first_turnpoint = route.turnpoints()[0].index;
        for fix in &fixes[..=first_turnpoint] {
            assert!(rank(fix) >= rank(&start.fix), "{name}");
        }
        let complete = solve_with_finish(fixes, start.fix, route.min_finish_altitude());
        let difference = perimeter(&complete) - route.distance();
        assert_le!(difference.abs(), TRIANGLE_TOLERANCE, "{name}");
    }
    if let Some(route) = &closing.out_and_return {
        assert_ge!(route.distance() / 2., outbound(&real), "{name}");
        let complete = solve_with_finish(fixes, route.start().fix, route.min_finish_altitude());
        let difference = outbound(&complete) - route.distance() / 2.;
        assert_le!(difference.abs(), LEG_TOLERANCE, "{name}");
    }

    // Without altitude differences, a finish at the first fix permits all
    // triangles, and the straight line is the longest leg between a start and a
    // turnpoint.
    let level = fixes.iter().map(|fix| {
        let (latitude, longitude) = (fix.latitude(), fix.longitude());
        Fix::new(fix.time(), latitude, longitude, 0).unwrap()
    });
    let level: Vec<_> = level.collect();
    let all = solve_with_finish(&level, level[0], 0);
    let lines = optimizer(RouteSet::STRAIGHT_LINE, &level).solve();
    let line = lines.straight_line.map_or(0., |line| line.distance());
    let expected = [perimeter(&all), line];
    assert_same_distances(distances(closing, &real), expected, name);
}

/// Projects a flight after each fix, and checks some of the results.
fn check(name: &str, fixes: &[Fix]) {
    let [mut live, mut without_projections] = [0; 2].map(|_| optimizer(closed_routes(), &[]));
    for (i, &fix) in fixes.iter().enumerate() {
        live.push(fix).unwrap();
        without_projections.push(fix).unwrap();
        let closing = live.project_closing();
        assert_eq!(live.solve(), without_projections.solve(), "{name}");
        if i % 5 == 4 {
            assert_valid(&closing, &fixes[..=i], name);
            assert_valid(&project(&fixes[..=i]), &fixes[..=i], name);
        }
    }
}

#[test]
fn generated_flights() {
    for seed in 0..15 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 80) {
            check(&name, &fixes);
            check(&name, &traces::with_jumps(&mut rng, &fixes, 30));
        }
    }
}

/// New fixes can arrive during each part of the calculation.
#[test]
fn interrupted_projections() {
    for seed in 0..40 {
        let mut rng = Rng::new(seed);
        for (name, mut fixes) in traces::scenarios(seed, 200) {
            if seed % 2 == 0 {
                fixes = traces::with_jumps(&mut rng, &fixes, 30);
            }
            let mut live = optimizer(closed_routes(), &[]);
            let mut n = 0;
            let mut is_final = false;
            while n < fixes.len() || !is_final {
                while n < fixes.len() && (n == 0 || rng.unit() < 0.6) {
                    live.push(fixes[n]).unwrap();
                    n += 1;
                }
                let mut steps = 0..rng.index(100);
                let solution = live.project_closing_while(|| steps.next().is_some());
                is_final = matches!(solution, Solution::Final(_));
                if let Solution::Final(closing) = solution {
                    let real = live.solve();
                    let mut scratch = optimizer(closed_routes(), &fixes[..n]);
                    let expected = distances(&scratch.project_closing(), &scratch.solve());
                    assert_same_distances(distances(&closing, &real), expected, &name);
                }
            }
            assert_valid(&live.project_closing(), &fixes, &name);
        }
    }
}

/// A flight along two legs of a triangle. The second fix is nearer to the last
/// one than the first fix.
fn two_legs() -> [Fix; 5] {
    [
        fix(50., 6., 2500),
        fix(50.05, 6.1, 1800),
        fix(50., 6., 1200),
        fix(50.5, 6., 1500),
        fix(50.25, 6.6, 700),
    ]
}

#[test]
fn routes_to_the_start() {
    let closing = project(&two_legs());

    let triangle = assert_some!(closing.triangle);
    assert_eq!(indices(&triangle), [1, 2, 3, 4]);
    assert_le!((triangle.distance() - 157_687.588).abs(), 0.001);
    assert_le!((triangle.distance_to_start() - 42_094.745).abs(), 0.001);
    assert_le!((triangle.bearing_to_start() - 238.289).abs(), 0.001);
    assert_eq!(triangle.min_finish_altitude(), 800);

    let route = assert_some!(closing.out_and_return);
    assert_eq!(indices(&route), [2, 3]);
    assert_le!((route.distance() - 111_233.878).abs(), 0.001);
    assert_eq!(route.min_finish_altitude(), 200);
}

/// The finish is at the start, and 1 m too low.
#[test]
fn finish_below_the_minimum_altitude() {
    let fixes = two_legs();
    let closing = project(&fixes);
    let [triangle, route] = [closing.triangle, closing.out_and_return].map(Option::unwrap);
    for (altitude, is_valid) in [(800, true), (799, false)] {
        let complete = solve_with_finish(&fixes, triangle.start().fix, altitude);
        assert_eq!(complete.triangle.is_some(), is_valid);
    }
    for (altitude, is_valid) in [(200, true), (199, false)] {
        let complete = solve_with_finish(&fixes, route.start().fix, altitude);
        assert_eq!(outbound(&complete) > 50_000., is_valid);
    }
}

#[test]
fn near_the_start_but_too_low() {
    let finish = fix(50.052, 6.1, 799);
    let triangle = assert_some!(project(&[&two_legs()[..], &[finish]].concat()).triangle);
    assert_eq!(triangle.start().index, 1);
    assert_le!((triangle.distance_to_start() - 222.5).abs(), 0.1);
}

/// The real routes are as good as the projected ones after the finish.
#[test]
fn no_routes_after_the_finish() {
    let finish = fix(50., 6., 1000);
    let mut live = optimizer(closed_routes(), &two_legs());
    live.project_closing();
    live.push(finish).unwrap();
    let scratch = project(&[&two_legs()[..], &[finish]].concat());
    for closing in [live.project_closing(), scratch] {
        assert_none!(closing.triangle);
        assert_none!(closing.out_and_return);
    }
}

#[test]
fn lowest_start_at_one_place() {
    let altitudes = [900, 1500, 600, 1200, 600, 700];
    let starts = altitudes.map(|altitude| fix(50., 6., altitude));
    let turnpoints = [fix(50.5, 6., 300), fix(50.25, 6.6, 300)];
    let closing = project(&[&starts[..], &turnpoints].concat());
    for route in [closing.triangle, closing.out_and_return] {
        assert_eq!(assert_some!(route).start().index, 2);
    }
}

/// A search that does not exclude most of these routes needs many millions of
/// steps.
#[test]
fn long_periods_in_one_place() {
    let laps = [150., 1000., 5000.].map(|radius| local_flights::laps(3600, radius));
    for fixes in [local_flights::wait(3600)].into_iter().chain(laps) {
        let mut live = optimizer(closed_routes(), &[]);
        let mut steps = 0;
        let mut count = || {
            steps += 1;
            true
        };
        for &fix in &fixes {
            live.push(fix).unwrap();
            live.project_closing_while(&mut count);
        }
        assert_valid(&live.project_closing(), &fixes, "live");
        assert_valid(&project(&fixes), &fixes, "scratch");
        assert_le!(steps, 2_000_000);
    }
}

#[test]
fn selected_routes() {
    for selected in [
        RouteSet::EMPTY,
        RouteSet::FREE_5_TURNPOINTS,
        RouteSet::TRIANGLE,
        RouteSet::OUT_AND_RETURN,
        RouteSet::ALL,
    ] {
        let closing = optimizer(selected, &two_legs()).project_closing();
        let has_route = [closing.triangle, closing.out_and_return].map(|route| route.is_some());
        let expected = [RouteSet::TRIANGLE, RouteSet::OUT_AND_RETURN];
        assert_eq!(has_route, expected.map(|route| selected.contains(route)));
    }
}

#[test]
fn no_routes_without_a_flight() {
    for fixes in [vec![], local_flights::wait(1), vec![fix(50., 6., 200); 5]] {
        let closing = project(&fixes);
        assert_none!(closing.triangle);
        assert_none!(closing.out_and_return);
    }
}

#[test]
fn project_closing_while_continues_an_interrupted_calculation() {
    let mut optimizer = ContestOptimizer::all();
    let none = optimizer.project_closing_while(|| false);
    assert_matches!(none, Solution::Final(_));
    for fix in two_legs() {
        optimizer.push(fix).unwrap();
    }

    let solution = loop {
        let mut steps = 0..1;
        let solution = optimizer.project_closing_while(|| steps.next().is_some());
        if matches!(solution, Solution::Final(_)) {
            break solution;
        }
    };
    assert_eq!(solution, Solution::Final(project(&two_legs())));
    assert_eq!(optimizer.project_closing_while(|| false), solution);
}
