aeroscore
==============================================================================

[![CI](https://github.com/glide-rs/aeroscore-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/glide-rs/aeroscore-rs/actions/workflows/ci.yml)

Algorithms for Glider Pilots

`aeroscore` finds the best free distance routes, the largest FAI triangle, the
best out-and-return, the longest straight lines, and the best speed routes of a
glider flight for online contests such as WeGlide and OLC. It works during the
flight: add one GPS fix at a time, and get the current best routes after each
fix.


Features
------------------------------------------------------------------------------

- Free distance with at most 5 turnpoints (WeGlide Free, OLC Classic) and with
  at most 3 turnpoints (DMSt)
- The largest FAI triangle and the best out-and-return, with at most 1 km between
  the start and the finish
- The longest straight line between any two fixes, and the longest one from the
  first fix (OLC Distance)
- The best speed route of at most two hours with at most 2 turnpoints (WeGlide
  Speed, DMSt) and with at most 3 turnpoints (Speed-OLC)
- Raw points for WeGlide Free, DMSt flights without a declared task, OLC Plus,
  WeGlide Speed, the DMSt speed score, and Speed-OLC
- Distances on the WGS84 ellipsoid, with an accuracy of 1 m
- The 1000 m rule: the start altitude is lower than the finish altitude plus
  1000 m (not for the straight lines). For the speed routes, the finish is not
  lower than the start.
- A projection of the free distance for the way home: the best route if the
  glider now flies straight home with a given glide ratio. The route can also
  finish before the glider is too low for the 1000 m rule.
- The largest FAI triangle and the best out-and-return that the glider can still
  complete by flying back to their start, with the distance, the direction, and
  the minimum altitude there
- Calculations that can be interrupted and continued

A contest server can give a different result, for example if it uses another
altitude source or selects the route in a flat projection.

The points do not include the handicap of the aircraft. Declared tasks and the
OLC League are not supported.


Usage
------------------------------------------------------------------------------

```rust
use aeroscore::{ContestOptimizer, Fix, RouteSet};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // Use `ContestOptimizer::all()` for all contests
    let mut optimizer = ContestOptimizer::new(RouteSet::WEGLIDE | RouteSet::WEGLIDE_SPEED);

    // Time in seconds, latitude and longitude in degrees, altitude in meters
    optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    optimizer.push(Fix::new(1800, 50.75, 6.92, 1410)?)?;
    optimizer.push(Fix::new(3600, 50.41, 6.53, 980)?)?;

    let routes = optimizer.solve();
    if let Some(route) = &routes.free_5_turnpoints {
        println!("{:.1} km", route.distance() / 1000.);
        for point in route.points() {
            println!("fix {}: {:?}", point.index, point.fix);
        }
    }
    if let Some(triangle) = &routes.triangle {
        println!("FAI triangle: {:.1} km", triangle.distance() / 1000.);
    }
    if let Some(score) = routes.weglide() {
        println!("WeGlide Free: {:.2} points", score.points());
    }
    if let Some(score) = routes.weglide_speed() {
        println!("WeGlide Speed: {:.2} points", score.points());
    }

    Ok(())
}
```

`solve()` blocks until the result is final. Use `solve_while()` to limit the
calculation time.

During the flight, `project()` answers what the free distance is if the glider
now flies home:

```rust
use aeroscore::{ContestOptimizer, FinalGlide, Fix, RouteSet};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut optimizer = ContestOptimizer::new(RouteSet::WEGLIDE);
    optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    optimizer.push(Fix::new(3600, 50.75, 6.92, 1410)?)?;

    // Home position, arrival altitude in meters, and glide ratio over the ground
    let glide = FinalGlide::new(50.82, 6.18, 400, 40.)?;
    let projected = optimizer.project(glide);
    if let Some(route) = &projected.free_5_turnpoints {
        println!("{:.1} km at home", route.distance() / 1000.);
    }
    let level_distance = projected.level_distance() / 1000.;
    println!("{level_distance:.1} km without a loss of altitude before the glide");

    Ok(())
}
```

The arrival altitude must come from the same source as the altitudes of the
fixes. `project_while()` limits the calculation time.

`project_closing()` returns the largest FAI triangle and the best out-and-return
if the glider now flies back to their start:

```rust
use aeroscore::{ContestOptimizer, Fix, RouteSet};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut optimizer = ContestOptimizer::new(RouteSet::TRIANGLE | RouteSet::OUT_AND_RETURN);
    optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    optimizer.push(Fix::new(1800, 50.75, 6.92, 1410)?)?;
    optimizer.push(Fix::new(3600, 50.41, 6.53, 980)?)?;

    if let Some(triangle) = optimizer.project_closing().triangle {
        println!("FAI triangle: {:.1} km", triangle.distance() / 1000.);
        let distance = triangle.distance_to_start() / 1000.;
        let bearing = triangle.bearing_to_start();
        let altitude = triangle.min_finish_altitude();
        println!("Fly {distance:.1} km to {bearing:.0}°, finish at {altitude} m or above");
    }

    Ok(())
}
```

A finish is possible anywhere within 1 km of the start. The minimum altitude only
comes from the 1000 m rule. It can be below the ground, and the optimizer does
not check if the glider can arrive there at this altitude.

A `RouteSet` selects contests such as `WEGLIDE`, single routes such as
`TRIANGLE`, or both. All other routes and scores are `None`.


Performance
------------------------------------------------------------------------------

Recorded flights with 28,000 to 44,000 fixes need 0.4 to 2.9 seconds on an Apple
M2 Pro. These flights are 8 to 12 hours long, with one fix for each second.
During a flight, the calculation after a new fix usually needs less than 0.1 ms.
The slowest measured one needed 162 ms.

The triangle and the out-and-return add at most 0.06 seconds for a recorded
flight with up to 54,000 fixes. With a calculation after each fix, they add at
most 0.8 seconds in total and 11 ms for one fix.

The speed routes add at most 0.9 seconds for a recorded flight. With a
calculation after each fix, they add at most 11 seconds in total and 8 ms for one
fix. An optimizer does not look for them if the `RouteSet` does not contain them.

A smaller `RouteSet` needs less time. For the 15 recorded flights in this
repository, with a calculation after each fix, all routes need 25 seconds in
total. `WEGLIDE` needs 8 seconds, `OLC_PLUS` 7 seconds, and `DMST_FREE`
11 seconds.

A projection after each fix adds at most 6 seconds in total for these recorded
flights, and at most 12 seconds for other recorded flights with up to 54,000
fixes. Most single projections need approximately 0.1 ms. The slowest one needed
approximately 0.3 seconds, because the glider reached a new altitude level.
`project_while()` can interrupt it.

The closed routes that the glider can still complete add at most 1.5 seconds in
total for these recorded flights, with a calculation after each fix. Most of
these calculations need less than 0.05 ms. The slowest one needed 2.1 ms.

The calculation time has no fixed limit. Long generated flights with many routes
of almost the same distance can need minutes. The worst case for the speed routes
is a straight line with GPS noise. After two hours, each fix can need more than
100 ms, so a calculation for a line of 15 hours can need an hour.


License
-------------------------------------------------------------------------------

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in this crate by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.
