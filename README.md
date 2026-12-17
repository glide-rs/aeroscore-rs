aeroscore
==============================================================================

`aeroscore` is a Rust library that finds the best routes of a glider flight for
online contests such as [WeGlide], [DMSt], and [OLC].

[WeGlide]: https://www.weglide.org/
[DMSt]: https://docs.weglide.org/contests/national/dmst.html
[OLC]: https://www.onlinecontest.org/

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/overview-dark.svg">
  <img alt="The track of one flight with four routes: 1,023 km free distance, 719 km FAI triangle, 481 km out-and-return, and 286 km in the best two hours" src="docs/images/overview.svg">
</picture>

It works for complete flights and also incrementally during the flight. You add
one GPS fix at a time and can ask for the best routes after each of them. This
usually takes much less than a millisecond, also on a phone. The distances are
within 1 m of the best possible route.

You can try it with your own flight in the [demo]. Drop an IGC file on the page,
and your browser shows the routes on a map.

[demo]: https://glide-rs.github.io/aeroscore-rs/


Usage
------------------------------------------------------------------------------

```rust
use aeroscore::{ContestOptimizer, Fix, RouteSet};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut optimizer = ContestOptimizer::new(RouteSet::WEGLIDE);

    // Time in seconds, latitude and longitude in degrees, altitude in meters
    optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    optimizer.push(Fix::new(1800, 50.75, 6.92, 1410)?)?;
    optimizer.push(Fix::new(3600, 50.41, 6.53, 980)?)?;

    let routes = optimizer.solve();
    if let Some(route) = &routes.free_5_turnpoints {
        println!("Free distance: {:.1} km", route.distance() / 1000.);
    }
    if let Some(score) = routes.weglide() {
        println!("WeGlide Free: {:.2} points", score.points());
    }

    Ok(())
}
```

The `RouteSet` selects the routes that you need, either for a contest or one by
one. `solve()` blocks until the result is final, `solve_while()` can stop
earlier and returns the best routes that it knows at that time.


Routes
------------------------------------------------------------------------------

A route has a start, a number of turnpoints, and a finish. All of them are
recorded fixes in time order, and the distances are measured on the WGS84
ellipsoid.

The contests limit the loss of altitude between the start and the finish. For
most routes, the finish must be at most 1000 m below the start. For speed
routes, it must be at least as high as the start. Only the OLC Distance has no
limit.

### Free distance

The longest route with a limited number of turnpoints. WeGlide Free and OLC
Classic allow 5 turnpoints, the DMSt allows 3.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/free-distance-dark.svg">
  <img alt="The same flight with two routes: 1,023 km with 5 turnpoints and 953 km with 3 turnpoints" src="docs/images/free-distance.svg">
</picture>

### FAI triangle and out-and-return

For both routes, the finish must be at most 1 km away from the start.

The FAI triangle is the largest triangle between three turnpoints. Its shortest
leg must have at least 28 % of the total distance. From 500 km, 25 % is
sufficient if the longest leg has at most 45 %. The start does not need to be at
a corner of the triangle.

The out-and-return has one turnpoint, as far away from the start as possible.
The distance is two times the longer leg.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/closed-routes-dark.svg">
  <img alt="The same flight with a 403 km FAI triangle and a 307 km out-and-return. The shortest leg of the triangle has 28 % of the distance. A circle of 1 km around the start contains the finish." src="docs/images/closed-routes.svg">
</picture>

### Straight lines

The longest line between any two fixes, and the longest line from the first fix
of the flight, which the OLC calls OLC Distance.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/lines-dark.svg">
  <img alt="The same flight with a line of 383 km between two fixes and a line of 326 km from the first fix" src="docs/images/lines.svg">
</picture>

### Speed routes

The longest route within two hours, with at most 2 turnpoints for WeGlide Speed
and the DMSt League, and with at most 3 for Speed-OLC. The finish must not be
lower than the start.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/speed-routes-dark.svg">
  <img alt="A speed route of 215 km with 2 turnpoints, and the altitude of the flight. The route starts at 3,323 m and finishes two hours later at 3,328 m." src="docs/images/speed-routes.svg">
</picture>


Contest scores
------------------------------------------------------------------------------

`aeroscore` combines these routes into the points of a contest:

| Contest | Points for each kilometer |
| --- | --- |
| WeGlide Free | 1.0 for the free distance, plus the better one of 0.3 for the FAI triangle and 0.2 for the out-and-return |
| DMSt without a declared task | The best one of 1.0 for the free distance, 1.4 for the FAI triangle, 1.3 for the out-and-return, and 1.3 for the straight line |
| OLC Plus | 1.0 for the free distance, plus 0.3 for the FAI triangle, plus 0.3 for the OLC Distance |
| WeGlide Speed, DMSt League, Speed-OLC | 0.5 for the speed route (equals the average speed over 2 hours) |

The points do not include the handicap factor of the glider type.


During the flight
------------------------------------------------------------------------------

Two calculations help with the decision where to fly next.

`project()` returns the free distance that you would get if you flew home now.
It needs the position of your home, the arrival altitude, and a glide ratio.
With these values it also knows how far you must fly without a loss of altitude
before you can glide home. If you would arrive too low for the 1000 m rule, the
route can finish earlier on the way home.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/way-home-dark.svg">
  <img alt="A flight after three hours and 15 minutes: 219 km so far, and 287 km after the flight home. A graph shows both values for the complete flight." src="docs/images/way-home.svg">
</picture>

`project_closing()` returns the largest FAI triangle and the best out-and-return
that you could still complete if you flew back to their start point. It tells
you the distance, the direction, and the altitude that you need there for the
1000 m rule.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/way-back-dark.svg">
  <img alt="A flight with a closed FAI triangle of 167 km. The glider can complete one of 332 km if it flies 59 km back to the start. A graph shows both values for the complete flight." src="docs/images/way-back.svg">
</picture>


Precision
------------------------------------------------------------------------------

The free distances, the speed routes, the FAI triangle, and the straight lines
are at most 1 m shorter than the best possible route. The same applies to the
leg of the out-and-return from the start to the turnpoint.

For 13 of the recorded flights in this repository, we compare 50 distances with
the ones that WeGlide shows. 46 of them differ by at most 0.25 km. The largest
difference is 1.9 km for a straight line of 950 km, because WeGlide did not
apply the 1000 m limit to this line due to a bug. The next one is 1.4 km for a
flight of 992 km. Our route is longer there, because WeGlide selected its
route in a flat projection.

For the projected free distance, the 1 m limit applies to finishes at home
and to finishes on the way home at altitudes that are multiples of 100 m.
If the glider arrives above the planned altitude, this comparison rounds the
altitude at home down to a multiple of 100 m. `project()` also checks some
finishes between these altitudes. It can still miss a route that is several
kilometers longer.


Performance
------------------------------------------------------------------------------

We measured the 15 recorded flights in this repository. Most of them have one
fix for each second, and the longest one has 53,382 fixes. All route types were
selected. For each calculation, we used the median time of five runs.

| Calculation | | Apple M2 Pro | Galaxy S23 |
| --- | --- | --: | --: |
| Complete flight | median | 0.34 s | 0.50 s |
| | slowest | 1.77 s | 3.67 s |
| New fix | median | 0.021 ms | 0.027 ms |
| | p99 | 0.52 ms | 0.70 ms |
| | slowest | 21 ms | 40 ms |
| `project()` | median | 0.014 ms | 0.018 ms |
| | p99 | 0.053 ms | 0.086 ms |
| | slowest | 59 ms | 100 ms |
| `project_closing()` | median | 0.013 ms | 0.018 ms |
| | p99 | 0.053 ms | 0.073 ms |
| | slowest | 2.2 ms | 3.2 ms |
| Peak heap usage | median | 29.9 MB | 29.9 MB |
| | largest | 86.7 MB | 86.7 MB |

For a complete flight, there is one calculation after the last fix. The other
three calculations ran after each of the 300,015 fixes. The p99 value means that
99 % of them were at least as fast. For each flight, we measured the optimizer's
peak heap usage with both projections. You can repeat the measurement with
`cargo bench --bench flight_statistics`.

If you only need some of the routes, select them with a `RouteSet`. The WeGlide
Free routes, for example, take about a third of the time that all routes need.

The calculation time depends on the shape of the flight and has no upper limit.
The slowest case we know is a straight line of 15 hours with GPS noise. It can
take an hour, because so many routes have almost the same length. Use
`solve_while()` to stop a calculation early. The projections have the same
option.

These calculations are single-threaded. For use during a flight, the threading
overhead is usually larger than the calculation time. If you want to calculate
multiple flights in parallel, you can use a thread pool or
[`rayon`](https://docs.rs/rayon/).


Limitations
------------------------------------------------------------------------------

- Declared tasks and the OLC League are not supported.
- `aeroscore` does not read IGC files and does not know when an engine runs. Use
  one `ContestOptimizer` for each section of the flight without engine use.
- GPS errors are not removed. A wrong fix can make a route too long.


License
-------------------------------------------------------------------------------

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in this crate by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.
