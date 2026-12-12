use crate::Fix;
use crate::free::{FreeDistance, Turnpoints};

/// Finds the best free distance routes of a flight while it is in progress.
///
/// Add each new fix with [`push()`](Self::push), in time order. The optimizer
/// keeps its results between calls. A calculation after each fix usually needs
/// about the same total time as one calculation for the complete flight. On a
/// difficult flight, it can need several times as much.
///
/// One optimizer covers one section of a flight without engine use. The caller
/// finds these sections and removes bad GPS fixes. The optimizer uses all fixes
/// that it gets. This documentation calls them the *flight*.
///
/// # Rules
///
/// - A route has a start, turnpoints, and a finish. They are recorded fixes in
///   time order. The number of turnpoints is limited. [`Routes`] contains the
///   best route for each limit.
/// - **1000 m rule:** The altitude of the start must be lower than the altitude
///   of the finish plus 1000 m.
/// - Distances are geodesics on the WGS84 ellipsoid. A geodesic is the shortest
///   line on its surface.
///
/// The best route is the one with the greatest distance that obeys these rules.
///
/// # Accuracy, time, and memory
///
/// The distances are within 1 m of the greatest possible distances. A contest
/// server can give a different result, for example if it uses another altitude
/// source or selects the route in a flat projection.
///
/// The calculation time depends on the flight and has no fixed limit. A
/// recorded flight of 10 hours with one fix for each second usually needs 1 to
/// 2 seconds on a desktop computer. A generated flight can need minutes if it
/// has a very large number of routes with almost the same distance.
///
/// The memory is proportional to the number of fixes. A flight with 54,000
/// fixes needs less than 100 MB.
///
/// # Examples
///
/// ```
/// use aeroscore::{ContestOptimizer, Fix};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut optimizer = ContestOptimizer::new();
/// optimizer.push(Fix::new(50.82, 6.18, 1250)?);
/// optimizer.push(Fix::new(50.75, 6.92, 1410)?);
/// optimizer.push(Fix::new(50.41, 6.53, 980)?);
///
/// let routes = optimizer.solve();
/// let route = routes.free_5_turnpoints.ok_or("the flight has no fixes")?;
/// assert_eq!(route.distance().round(), 99_599.);
/// assert_eq!(route.points().len(), 3);
/// # Ok(())
/// # }
/// ```
pub struct ContestOptimizer {
    free: FreeDistance,
}

impl ContestOptimizer {
    /// Creates an optimizer for a flight without fixes.
    pub fn new() -> Self {
        Self {
            free: FreeDistance::new(),
        }
    }

    /// Adds the next fix of the flight.
    ///
    /// The calculation of the routes occurs in [`solve()`](Self::solve), not in
    /// this function. At most one call for each flight needs some milliseconds:
    /// the first one with a fix more than 2,000 km from the first fix of the
    /// flight. The optimizer then updates stored values.
    pub fn push(&mut self, fix: Fix) {
        self.free.push(fix);
    }

    /// Returns the best routes for all fixes so far.
    ///
    /// This function blocks until the calculation is complete.
    pub fn solve(&mut self) -> Routes {
        while !self.free.is_final() {
            self.free.step();
        }
        self.routes()
    }

    fn routes(&self) -> Routes {
        Routes {
            free_5_turnpoints: self.route(Turnpoints::Five),
            free_3_turnpoints: self.route(Turnpoints::Three),
        }
    }

    fn route(&self, turnpoints: Turnpoints) -> Option<Route> {
        let fixes = self.free.fixes();
        if fixes.is_empty() {
            return None;
        }
        let (distance, indices) = self.free.longest(turnpoints);
        let mut points: Vec<_> = indices
            .map(|index| RoutePoint {
                index,
                fix: fixes[index],
            })
            .collect();
        points.dedup_by_key(|point| point.index);
        Some(Route { distance, points })
    }
}

impl Default for ContestOptimizer {
    fn default() -> Self {
        Self::new()
    }
}

/// The best free distance routes of a flight.
///
/// A route is `None` only if the flight has no fixes.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct Routes {
    /// The best route with at most 5 turnpoints between the start and the
    /// finish, as in WeGlide Free and OLC Classic.
    pub free_5_turnpoints: Option<Route>,
    /// The best route with at most 3 turnpoints between the start and the
    /// finish, as in the DMSt.
    pub free_3_turnpoints: Option<Route>,
}

/// A route that obeys the [rules](ContestOptimizer#rules) of
/// [`ContestOptimizer`].
#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    distance: f64,
    points: Vec<RoutePoint>,
}

impl Route {
    /// Returns the sum of the distances between consecutive points in meters.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Returns the start, the turnpoints, and the finish in time order.
    ///
    /// The list contains only the points that the route uses, so no fix occurs
    /// two times. A route with a distance of 0 has only one point, which is the
    /// start and the finish.
    pub fn points(&self) -> &[RoutePoint] {
        &self.points
    }
}

/// A start, turnpoint, or finish of a [`Route`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoutePoint {
    /// The index of the fix in the order of the calls of
    /// [`ContestOptimizer::push()`].
    ///
    /// The first fix has the index 0.
    pub index: usize,
    /// The fix itself.
    pub fix: Fix,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::fix;
    use claims::{assert_le, assert_none, assert_some};

    fn indices(route: &Route) -> Vec<usize> {
        route.points().iter().map(|point| point.index).collect()
    }

    #[test]
    fn no_fixes() {
        let routes = ContestOptimizer::new().solve();
        assert_none!(routes.free_5_turnpoints);
        assert_none!(routes.free_3_turnpoints);
    }

    #[test]
    fn one_fix() {
        let mut optimizer = ContestOptimizer::new();
        optimizer.push(fix(50., 6., 200));
        let routes = optimizer.solve();
        for route in [routes.free_5_turnpoints, routes.free_3_turnpoints] {
            let route = assert_some!(route);
            assert_eq!(route.distance(), 0.);
            assert_eq!(indices(&route), [0]);
        }
    }

    #[test]
    fn routes_grow_with_the_flight() {
        let mut optimizer = ContestOptimizer::new();
        let fixes: Vec<_> = (0..8)
            .map(|i| fix(50. + f64::from(i % 2), 6., 1000 - i))
            .collect();
        for (i, &fix) in fixes.iter().enumerate() {
            optimizer.push(fix);
            let routes = optimizer.solve();

            // Each fix is one degree of latitude from the one before it.
            for (route, max_legs) in [(routes.free_5_turnpoints, 6), (routes.free_3_turnpoints, 4)]
            {
                let route = assert_some!(route);
                let legs = i.min(max_legs);
                assert_eq!(route.points().len(), legs + 1);
                assert_le!((route.distance() - 111_238.7 * legs as f64).abs(), 1.);
                for point in route.points() {
                    assert_eq!(point.fix, fixes[point.index]);
                }
            }
        }
    }
}
