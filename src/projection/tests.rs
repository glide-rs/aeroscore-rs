use super::*;
use crate::geodesic::Ellipsoid;
use crate::glide_path::GlidePath;
use crate::testing::{Rng, fix, local_flights, near_ties, traces};
use crate::{ContestOptimizer, RouteSet, Routes, Solution};
use claims::{
    assert_err, assert_ge, assert_le, assert_matches, assert_none, assert_ok, assert_some,
};

/// The largest permitted loss in meters.
const TOLERANCE: f64 = 1.;

/// The largest difference in meters between two results of the search for real
/// routes.
const REAL_TOLERANCE: f64 = 0.005;

fn both_free_distances() -> RouteSet {
    RouteSet::FREE_5_TURNPOINTS | RouteSet::FREE_3_TURNPOINTS
}

#[test]
fn valid_final_glide() {
    let glide = assert_ok!(FinalGlide::new(50.8, -6.2, -40, 38.5));
    assert_eq!(glide.latitude(), 50.8);
    assert_eq!(glide.longitude(), -6.2);
    assert_eq!(glide.arrival_altitude(), -40);
    assert_eq!(glide.glide_ratio(), 38.5);
}

#[test]
fn invalid_final_glide() {
    for glide_ratio in [0., -40., f64::INFINITY, f64::NAN] {
        let error = assert_err!(FinalGlide::new(50., 6., 200, glide_ratio));
        assert_matches!(error, InvalidFinalGlide::GlideRatio(_));
    }
    let error = assert_err!(FinalGlide::new(50., 6., 200, -0.5));
    assert_eq!(error.to_string(), "invalid glide ratio: -0.5");

    let error = assert_err!(FinalGlide::new(91., 6., 200, 40.));
    let message = "invalid coordinates: latitude 91, longitude 6";
    assert_eq!(error.to_string(), message);
}

fn optimizer(fixes: &[Fix]) -> ContestOptimizer {
    let mut optimizer = ContestOptimizer::new(both_free_distances());
    for &fix in fixes {
        optimizer.push(fix).unwrap();
    }
    optimizer
}

/// Returns the distances in meters of the real routes with at most 5 and at most
/// 3 turnpoints.
fn real_distances(fixes: &[Fix]) -> [f64; 2] {
    let routes = optimizer(fixes).solve();
    [routes.free_5_turnpoints, routes.free_3_turnpoints].map(|route| route.unwrap().distance())
}

fn projected(routes: &ProjectedRoutes) -> [&ProjectedRoute; 2] {
    let routes = [&routes.free_5_turnpoints, &routes.free_3_turnpoints];
    routes.map(|route| route.as_ref().unwrap())
}

/// Returns the finishes that the documentation of
/// [`ContestOptimizer::project()`] promises, from the highest to the lowest one.
fn finishes(path: &GlidePath, last: Fix, glide: FinalGlide) -> Vec<Fix> {
    let lowest = path.final_altitude();
    let mut altitudes: Vec<_> = (lowest.div_euclid(100)..=last.altitude().div_euclid(100))
        .map(|multiple| multiple * 100)
        .collect();
    if lowest == glide.arrival_altitude() {
        altitudes.push(lowest);
        altitudes.retain(|&altitude| altitude >= lowest);
    }
    altitudes.sort_by_key(|&altitude| -altitude);
    altitudes
        .into_iter()
        .map(|altitude| {
            let point = path.last_point_above(altitude);
            let place = point.unwrap().fix;
            Fix::new(last.time(), place.latitude(), place.longitude(), altitude).unwrap()
        })
        .collect()
}

/// Checks that the routes obey all rules, and that they are not shorter than the
/// real ones.
#[track_caller]
fn assert_valid(routes: &ProjectedRoutes, fixes: &[Fix], real: [f64; 2], name: &str) {
    let ellipsoid = Ellipsoid::wgs84();
    let last = fixes[fixes.len() - 1];
    let path = GlidePath::new(&ellipsoid, last, routes.glide());
    assert_eq!(routes.level_distance(), path.level_distance(), "{name}");
    for ((route, real), max_points) in projected(routes).into_iter().zip(real).zip([7, 5]) {
        let points: Vec<_> = route
            .points()
            .iter()
            .map(|point| match point {
                ProjectedPoint::Recorded(point) => {
                    assert_eq!(point.fix, fixes[point.index], "{name}");
                    point.fix
                }
                ProjectedPoint::Glide(point) => {
                    let place = fix(point.latitude(), point.longitude(), point.altitude());
                    let distance = path.distance_above(point.altitude()).unwrap();
                    let actual = ellipsoid.distance(&last, &place);
                    assert_le!(actual, distance + 1e-6, "{name}");
                    place
                }
            })
            .collect();
        let indices = route.points().iter().map(|point| match point {
            ProjectedPoint::Recorded(point) => point.index,
            ProjectedPoint::Glide(_) => fixes.len(),
        });
        assert!(indices.is_sorted_by(|a, b| a < b), "{name}");
        assert_le!(points.len(), max_points, "{name}");

        let [start, finish] = [points[0], points[points.len() - 1]];
        assert!(start.altitude() <= finish.altitude() + 1000, "{name}");
        let legs = points.windows(2);
        let length: f64 = legs.map(|leg| ellipsoid.distance(&leg[0], &leg[1])).sum();
        assert_le!((route.distance() - length).abs(), 1e-6, "{name}");
        assert_ge!(route.distance(), real - REAL_TOLERANCE, "{name}");
    }
}

/// Compares the routes with real routes of the same flight with additional
/// fixes on the way home.
#[track_caller]
fn assert_longest(routes: &ProjectedRoutes, fixes: &[Fix], name: &str) {
    assert_longest_with_real(routes, fixes, real_distances(fixes), name);
}

/// Does the same as [`assert_longest()`] with known distances of the real
/// routes.
#[track_caller]
fn assert_longest_with_real(routes: &ProjectedRoutes, fixes: &[Fix], real: [f64; 2], name: &str) {
    assert_valid(routes, fixes, real, name);

    let last = fixes[fixes.len() - 1];
    let path = GlidePath::new(&Ellipsoid::wgs84(), last, routes.glide());
    let finishes = finishes(&path, last, routes.glide());
    let expected = real_distances(&[fixes, &finishes].concat());
    // Both routes often have the same finish.
    let mut with_finish: Option<(Fix, [f64; 2])> = None;
    for (i, route) in projected(routes).into_iter().enumerate() {
        assert_ge!(route.distance(), expected[i] - TOLERANCE, "{name}");

        if let Some(ProjectedPoint::Glide(finish)) = route.points().last() {
            let finish = Fix::new(
                last.time(),
                finish.latitude(),
                finish.longitude(),
                finish.altitude(),
            );
            let finish = finish.unwrap();
            let (_, longest) = with_finish
                .filter(|(known, _)| *known == finish)
                .unwrap_or_else(|| (finish, real_distances(&[fixes, &[finish]].concat())));
            with_finish = Some((finish, longest));
            assert_le!(route.distance(), longest[i] + REAL_TOLERANCE, "{name}");
        }
    }
}

/// Returns a plan with a home near a random fix.
fn random_glide(rng: &mut Rng, fixes: &[Fix]) -> FinalGlide {
    let place = fixes[rng.index(fixes.len())];
    let latitude = (place.latitude() + rng.range(-0.3, 0.3)).clamp(-90., 90.);
    let longitude = (place.longitude() + rng.range(-0.3, 0.3)).clamp(-180., 180.);
    let arrival_altitude = rng.range(-100., 1500.) as i32;
    FinalGlide::new(latitude, longitude, arrival_altitude, rng.range(15., 60.)).unwrap()
}

/// Projects a flight with a plan that changes sometimes.
fn check(rng: &mut Rng, name: &str, fixes: &[Fix]) {
    let mut live = ContestOptimizer::new(both_free_distances());
    let mut glide = random_glide(rng, fixes);
    for (i, &fix) in fixes.iter().enumerate() {
        live.push(fix).unwrap();
        if rng.unit() < 0.2 {
            glide = random_glide(rng, fixes);
        }
        let routes = live.project(glide);
        if i % 4 == 3 {
            assert_longest(&routes, &fixes[..=i], name);
        }
    }
    let scratch = optimizer(fixes).project(glide);
    assert_longest(&scratch, fixes, name);
    assert_eq!(live.solve(), optimizer_after_each_fix(fixes));
}

/// Returns the routes of an optimizer without any projection.
fn optimizer_after_each_fix(fixes: &[Fix]) -> Routes {
    let mut optimizer = ContestOptimizer::new(both_free_distances());
    for &fix in fixes {
        optimizer.push(fix).unwrap();
        optimizer.solve();
    }
    optimizer.solve()
}

#[test]
fn generated_flights() {
    for seed in 0..15 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 60) {
            check(&mut rng, &name, &fixes);
        }
    }
}

#[test]
fn jumps_over_the_whole_globe() {
    for seed in 0..15 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 60) {
            let interval = 2 + rng.index(60);
            let fixes = traces::with_jumps(&mut rng, &fixes, interval);
            check(&mut rng, &name, &fixes);
        }
    }
}

/// The bounds need a larger slope limit for a home more than 2,000 km away.
#[test]
fn near_and_far_homes() {
    for seed in 0..5 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 200) {
            let mut optimizer = ContestOptimizer::new(both_free_distances());
            for (i, &fix) in fixes.iter().enumerate() {
                optimizer.push(fix).unwrap();
                if i % 40 != 39 {
                    continue;
                }
                let near = random_glide(&mut rng, &fixes);
                let home = rng.fix();
                let (latitude, longitude) = (home.latitude(), home.longitude());
                let far = FinalGlide::new(latitude, longitude, 300, 40.).unwrap();
                for glide in [near, far, near] {
                    assert_longest(&optimizer.project(glide), &fixes[..=i], &name);
                }
            }
        }
    }
}

/// Interrupts the calculation, adds fixes, and changes the plan at random times.
#[test]
fn interrupted_projections() {
    for seed in 0..30 {
        let mut rng = Rng::new(seed);
        for (name, fixes) in traces::scenarios(seed, 60) {
            let mut optimizer = ContestOptimizer::new(both_free_distances());
            let mut glide = random_glide(&mut rng, &fixes);
            let mut n = 0;
            loop {
                while n < fixes.len() && (n == 0 || rng.unit() < 0.4) {
                    optimizer.push(fixes[n]).unwrap();
                    n += 1;
                }
                if rng.unit() < 0.1 {
                    glide = random_glide(&mut rng, &fixes);
                }
                let mut steps = 0..rng.index(150);
                let solution = optimizer.project_while(glide, || steps.next().is_some());
                match solution {
                    Solution::Interim(routes) => {
                        let real = optimizer.solve_while(|| false);
                        let (Solution::Final(real) | Solution::Interim(real)) = real;
                        let real = [real.free_5_turnpoints, real.free_3_turnpoints];
                        let real = real.map(|route| route.unwrap().distance());
                        assert_valid(&routes, &fixes[..n], real, &name);
                    }
                    Solution::Final(routes) => {
                        assert_longest(&routes, &fixes[..n], &name);
                        if n == fixes.len() {
                            break;
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn project_while_continues_the_same_plan() {
    let (_, fixes) = traces::scenarios(0, 600).swap_remove(1);
    let mut optimizer = optimizer(&fixes);
    let glide = FinalGlide::new(0., 30., 300, 30.).unwrap();
    optimizer.solve();
    let mut calls = 0;
    let solution = loop {
        let mut steps = 0..1;
        let solution = optimizer.project_while(glide, || steps.next().is_some());
        calls += 1;
        if matches!(solution, Solution::Final(_)) {
            break solution;
        }
    };
    // The projection needs a table.
    assert_ge!(calls, 100);
    assert_eq!(solution, Solution::Final(optimizer.project(glide)));
    assert_matches!(optimizer.project_while(glide, || false), Solution::Final(_));
}

/// The longest path starts too high. The next fix permits a finish at 300 m.
#[test]
fn interrupted_search_for_a_lower_start() {
    let mut fixes = vec![fix(0., 0., 300); 16_384];
    fixes.extend([
        fix(0., -2., 1800),
        fix(0., -1.9, 1300),
        fix(0., 2., 1500),
        fix(0., -1., 1500),
        fix(0., 2., 1500),
        fix(0., -1., 1500),
        fix(0., 2., 400),
    ]);
    let mut live = optimizer(&fixes);
    live.solve();
    // At 400 m the only finish is at home. Lower plans also need the
    // same ceiling for an intermediate finish.
    for (altitude, max_steps) in [(400, 3000), (300, 20_000), (200, 20_000), (300, 100)] {
        let glide = FinalGlide::new(0., -2., altitude, 40.).unwrap();
        let mut calls = 0;
        let routes = loop {
            let mut steps = 0..200;
            let solution = live.project_while(glide, || {
                calls += 1;
                assert_le!(calls, max_steps);
                steps.next().is_some()
            });
            if let Solution::Final(routes) = solution {
                break routes;
            }
        };
        assert_longest(&routes, &fixes, "lower start");
    }
}

/// The start is 1,000 m above the last fix, so the finish cannot be lower.
///
/// The best finish is the point where the descent starts, or directly after it.
#[test]
fn finish_where_the_descent_starts() {
    let fixes = [fix(0., 0., 2050), fix(0., 1.8, 1050)];
    let glide = FinalGlide::new(0., 0., 0, 40.).unwrap();
    let routes = optimizer(&fixes).project(glide);
    let [route, _] = projected(&routes);

    let distance = 1.8 * 111_319.491;
    let level_distance = distance - 1050. * 40.;
    assert_le!((routes.level_distance() - level_distance).abs(), 0.01);
    assert_le!((route.distance() - distance - level_distance).abs(), 0.01);
    let points = route.points();
    assert_matches!(points[1], ProjectedPoint::Recorded(_));
    let ProjectedPoint::Glide(finish) = points[2] else {
        panic!("the finish is not on the way home");
    };
    assert_eq!(finish.altitude(), 1050);
}

/// The best route of a flight with one fix is a part of the way home.
#[test]
fn loss_of_1000_meters() {
    let fixes = [fix(0., 0., 1514)];
    let glide = FinalGlide::new(0., 0.544, 0, 40.).unwrap();
    let routes = optimizer(&fixes).project(glide);
    for route in projected(&routes) {
        assert_le!((route.distance() - 1000. * 40.).abs(), 0.01);
        let ProjectedPoint::Glide(finish) = route.points()[1] else {
            panic!("the finish is not on the way home");
        };
        assert_eq!(finish.altitude(), 514);
    }
}

#[test]
fn way_home_without_a_longer_route() {
    // The glider is already on the ground at home.
    let fixes = [fix(0., 0., 500), fix(0., 1., 1500), fix(0., 0., 500)];
    let mut optimizer = optimizer(&fixes);
    let glide = FinalGlide::new(0., 0., 500, 40.).unwrap();
    let projected = optimizer.project(glide).free_5_turnpoints.unwrap();
    let real = optimizer.solve().free_5_turnpoints.unwrap();
    assert_eq!(projected.distance(), real.distance());
    let points = real.points().iter().copied().map(ProjectedPoint::Recorded);
    assert_eq!(projected.points(), points.collect::<Vec<_>>());
}

/// No start is low enough for a finish at home, so the route must finish before
/// the glider is below 2,000 m.
#[test]
fn no_valid_start_for_the_arrival() {
    let fixes = [fix(0., 0., 3000), fix(0., 1., 3000)];
    let glide = FinalGlide::new(0., 1.5, 500, 10.).unwrap();
    let routes = optimizer(&fixes).project(glide);
    for route in projected(&routes) {
        let expected = 1.5 * 111_319.491 - 1500. * 10.;
        assert_le!((route.distance() - expected).abs(), 0.01);
        assert_valid(&routes, &fixes, real_distances(&fixes), "high start");
    }
}

#[test]
fn routes_that_are_not_selected() {
    let glide = FinalGlide::new(50., 6., 200, 40.).unwrap();
    for selected in [both_free_distances(), RouteSet::ALL] {
        let routes = ContestOptimizer::new(selected).project(glide);
        assert_eq!(routes.level_distance(), 0.);
        assert_none!(routes.free_5_turnpoints);
        assert_none!(routes.free_3_turnpoints);
    }

    let (_, fixes) = traces::scenarios(3, 60).swap_remove(0);
    let project = |selected| {
        let mut optimizer = ContestOptimizer::new(selected);
        for &fix in &fixes {
            optimizer.push(fix).unwrap();
        }
        optimizer.project(glide)
    };
    let distance = |route: Option<ProjectedRoute>| assert_some!(route).distance();
    let both = project(both_free_distances());
    let five = project(RouteSet::FREE_5_TURNPOINTS);
    assert_none!(five.free_3_turnpoints);
    let difference = distance(five.free_5_turnpoints) - distance(both.free_5_turnpoints);
    assert_le!(difference.abs(), TOLERANCE);
    let three = project(RouteSet::FREE_3_TURNPOINTS);
    assert_none!(three.free_5_turnpoints);
    let difference = distance(three.free_3_turnpoints) - distance(both.free_3_turnpoints);
    assert_le!(difference.abs(), TOLERANCE);

    let routes = project(RouteSet::TRIANGLE | RouteSet::STRAIGHT_LINE);
    assert_ge!(routes.level_distance(), 1.);
    assert_none!(routes.free_5_turnpoints);
    assert_none!(routes.free_3_turnpoints);
}

/// Two plans with a projection after each fix must not restart the tables.
#[test]
fn two_plans_share_the_tables() {
    let fixes = near_ties::wave(1_500);
    let steps = |plans: &[FinalGlide]| {
        let mut optimizer = ContestOptimizer::new(both_free_distances());
        let mut steps = 0;
        for &fix in &fixes {
            optimizer.push(fix).unwrap();
            optimizer.solve();
            for &glide in plans {
                optimizer.project_while(glide, || {
                    steps += 1;
                    true
                });
            }
        }
        steps
    };
    let a = FinalGlide::new(47., 8., 500, 30.).unwrap();
    let b = FinalGlide::new(47.1, 8.1, 620, 35.).unwrap();
    assert_le!(steps(&[a, b]), 3 * steps(&[a]).max(steps(&[b])));
}

/// The projections use more ceilings than there are tables.
#[test]
fn more_ceilings_than_tables() {
    let fixes = near_ties::wave(2_000);
    let mut optimizer = ContestOptimizer::new(both_free_distances());
    for (i, &fix) in fixes.iter().enumerate() {
        optimizer.push(fix).unwrap();
        if i % 250 == 249 {
            let real = real_distances(&fixes[..=i]);
            for arrival_altitude in (110..3_500).step_by(110) {
                let glide = FinalGlide::new(47., 8., arrival_altitude, 30.).unwrap();
                let routes = optimizer.project(glide);
                if arrival_altitude % 550 == 0 {
                    assert_longest_with_real(&routes, &fixes[..=i], real, "wave");
                }
            }
        }
    }
}

/// A bound that is too weak does not change the result, but the projection needs
/// many more steps.
#[test]
fn bounds_limit_the_work() {
    for (name, fixes, steps_per_fix) in [
        ("wait", local_flights::wait(3_000), 8),
        ("laps", local_flights::laps(3_000, 1_000.), 8),
        ("straight glide", traces::straight_glide(54_000), 60),
        ("wave", near_ties::wave(2_500), 60),
    ] {
        let home = fixes[0];
        let glide = FinalGlide::new(home.latitude(), home.longitude(), 100, 40.).unwrap();
        let mut optimizer = ContestOptimizer::new(both_free_distances());
        let mut steps = 0;
        for &fix in &fixes {
            optimizer.push(fix).unwrap();
            optimizer.solve();
            optimizer.project_while(glide, || {
                steps += 1;
                true
            });
        }
        assert_le!(steps / fixes.len(), steps_per_fix, "{name}");
    }
}
