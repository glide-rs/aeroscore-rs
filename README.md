aeroscore
==============================================================================

[![CI](https://github.com/glide-rs/aeroscore-rs/actions/workflows/ci.yml/badge.svg)](https://github.com/glide-rs/aeroscore-rs/actions/workflows/ci.yml)

Algorithms for Glider Pilots

`aeroscore` finds the best free distance routes, the largest FAI triangle, the
best out-and-return, and the longest straight lines of a glider flight for
online contests such as WeGlide and OLC. It works during the flight: add one GPS
fix at a time, and get the current best routes after each fix.


Features
------------------------------------------------------------------------------

- Free distance with at most 5 turnpoints (WeGlide Free, OLC Classic) and with
  at most 3 turnpoints (DMSt)
- The largest FAI triangle and the best out-and-return, with at most 1 km between
  the start and the finish
- The longest straight line between any two fixes, and the longest one from the
  first fix (OLC Distance)
- Raw points for WeGlide Free, DMSt flights without a declared task, and OLC
  Plus
- Distances on the WGS84 ellipsoid, with an accuracy of 1 m
- The 1000 m rule: the start altitude is lower than the finish altitude plus
  1000 m (not for the straight lines)
- Calculations that can be interrupted and continued

A contest server can give a different result, for example if it uses another
altitude source or selects the route in a flat projection.

The points do not include the handicap of the aircraft. Speed scores and
declared tasks are not supported.


Usage
------------------------------------------------------------------------------

```rust
use aeroscore::{ContestOptimizer, Fix};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut optimizer = ContestOptimizer::new();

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

    Ok(())
}
```

`solve()` blocks until the result is final. Use `solve_while()` to limit the
calculation time.


Performance
------------------------------------------------------------------------------

Recorded flights with 28,000 to 44,000 fixes need 0.7 to 1.9 seconds on an Apple
M2 Pro. These flights are 8 to 12 hours long, with one fix for each second.
During a flight, the calculation after a new fix usually needs less than 0.1 ms.
The slowest measured one needed 162 ms.

The triangle and the out-and-return add at most 0.06 seconds for a recorded
flight with up to 54,000 fixes. With a calculation after each fix, they add at
most 0.8 seconds in total and 11 ms for one fix.

The calculation time has no fixed limit. Long generated flights with many routes
of almost the same distance can need minutes.


License
-------------------------------------------------------------------------------

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in this crate by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.
