use crate::Fix;
use crate::closed::ClosedRoutes;
use crate::free::{FreeDistance, Turnpoints};

/// Finds the best contest routes of a flight while it is in progress.
///
/// These are the best free distance routes and the best out-and-return.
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
///   time order.
/// - **1000 m rule:** The altitude of the start must be lower than the altitude
///   of the finish plus 1000 m.
/// - Distances are geodesics on the WGS84 ellipsoid. A geodesic is the shortest
///   line on its surface.
///
/// ## Free distance
///
/// The distance is the sum of the distances between consecutive points. The
/// number of turnpoints is limited. [`Routes`] contains the route with the
/// greatest distance for each limit.
///
/// ## Out-and-return
///
/// The finish is at most 1,000 m away from the start, and the route has one
/// turnpoint. The best route has the longest leg from the start to the
/// turnpoint. Its finish is the one with the shortest leg back from the
/// turnpoint. The distance is two times the longer leg.
///
/// The distance can become up to 2 km smaller after a new fix, because the new
/// finish can have a shorter leg back. If several legs to a turnpoint have
/// exactly the same greatest length, the optimizer can return any of these
/// routes. Their distances can also differ by up to 2 km, and the result can
/// depend on when the calculations occur.
///
/// # Accuracy, time, and memory
///
/// The free distances in a [final](Solution::Final) result are within 1 m of
/// the greatest possible values. The same applies to the leg from the start to
/// the turnpoint of the out-and-return.
///
/// A contest server can give a different result, for example if it uses another
/// altitude source or selects the route in a flat projection. WeGlide can give
/// up to approximately 2 km more for an out-and-return, because it sometimes
/// selects a finish with a longer leg back.
///
/// The calculation time depends on the flight and has no fixed limit. A
/// recorded flight of 10 hours with one fix for each second usually needs 1 to
/// 2 seconds on a desktop computer. A generated flight can need minutes if it
/// has a very large number of routes with almost the same distance. Use
/// [`solve_while()`](Self::solve_while) to limit the time.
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
    closed: ClosedRoutes,
    free: FreeDistance,
}

impl ContestOptimizer {
    /// Creates an optimizer for a flight without fixes.
    pub fn new() -> Self {
        Self {
            closed: ClosedRoutes::new(),
            free: FreeDistance::new(),
        }
    }

    /// Adds the next fix of the flight.
    ///
    /// The calculation of the routes occurs in [`solve()`](Self::solve) and
    /// [`solve_while()`](Self::solve_while), not in this function. At most one
    /// call for each flight needs some milliseconds: the first one with a fix
    /// more than 2,000 km from the first fix of the flight. The optimizer then
    /// updates stored values.
    pub fn push(&mut self, fix: Fix) {
        self.closed.push(fix);
        self.free.push(fix);
    }

    /// Returns the best routes for all fixes so far.
    ///
    /// This function blocks until the calculation is complete.
    pub fn solve(&mut self) -> Routes {
        while !self.is_final() {
            self.step();
        }
        self.routes()
    }

    /// Returns the best known routes when the calculation is complete or when
    /// `keep_going` returns `false`.
    ///
    /// The optimizer calls `keep_going` before each step of the calculation.
    /// Most steps need less than a microsecond, so `keep_going` should be fast.
    /// A step on a long flight can need some milliseconds.
    ///
    /// If `keep_going` returns `false` at once, the result contains the routes
    /// that are already known. If the calculation is already complete, the
    /// optimizer does not call `keep_going` and returns [`Solution::Final`].
    ///
    /// The next call of this function or of [`solve()`](Self::solve) continues
    /// the calculation, also after further calls of [`push()`](Self::push).
    ///
    /// # Examples
    ///
    /// Limit the calculation time of one call to approximately 20 ms:
    ///
    /// ```
    /// use aeroscore::{ContestOptimizer, Fix, Solution};
    /// use std::time::{Duration, Instant};
    ///
    /// # fn main() -> Result<(), aeroscore::InvalidCoordinates> {
    /// let mut optimizer = ContestOptimizer::new();
    /// optimizer.push(Fix::new(50.82, 6.18, 1250)?);
    /// optimizer.push(Fix::new(50.75, 6.92, 1410)?);
    ///
    /// let deadline = Instant::now() + Duration::from_millis(20);
    /// match optimizer.solve_while(|| Instant::now() < deadline) {
    ///     Solution::Final(routes) => println!("{routes:?}"),
    ///     Solution::Interim(routes) => println!("{routes:?} or longer"),
    /// }
    /// # Ok(())
    /// # }
    /// ```
    pub fn solve_while(&mut self, mut keep_going: impl FnMut() -> bool) -> Solution {
        while !self.is_final() {
            if !keep_going() {
                return Solution::Interim(self.routes());
            }
            self.step();
        }
        Solution::Final(self.routes())
    }

    fn is_final(&self) -> bool {
        self.closed.is_final() && self.free.is_final()
    }

    /// Does one small part of the calculation.
    ///
    /// The out-and-return usually needs much less time than the free distance,
    /// so it comes first.
    fn step(&mut self) {
        if self.closed.is_final() {
            self.free.step();
        } else {
            self.closed.step();
        }
    }

    fn routes(&self) -> Routes {
        Routes {
            free_5_turnpoints: self.route(Turnpoints::Five),
            free_3_turnpoints: self.route(Turnpoints::Three),
            out_and_return: self.out_and_return(),
        }
    }

    fn out_and_return(&self) -> Option<OutAndReturn> {
        if self.free.fixes().is_empty() {
            return None;
        }
        let (distance, indices) = self.closed.out_and_return();
        let [start, turnpoint, finish] = indices.map(|index| self.point(index));
        Some(OutAndReturn {
            distance,
            start,
            turnpoint,
            finish,
        })
    }

    fn point(&self, index: usize) -> RoutePoint {
        let fix = self.free.fixes()[index];
        RoutePoint { index, fix }
    }

    fn route(&self, turnpoints: Turnpoints) -> Option<Route> {
        if self.free.fixes().is_empty() {
            return None;
        }
        let (distance, indices) = self.free.longest(turnpoints);
        let mut points: Vec<_> = indices.map(|index| self.point(index)).collect();
        points.dedup_by_key(|point| point.index);
        Some(Route { distance, points })
    }
}

impl Default for ContestOptimizer {
    fn default() -> Self {
        Self::new()
    }
}

/// The result of [`ContestOptimizer::solve_while()`].
#[derive(Clone, Debug, PartialEq)]
pub enum Solution {
    /// The best routes for all fixes so far.
    Final(Routes),
    /// The best known routes.
    ///
    /// They obey all rules, but better routes can exist. The out-and-return can
    /// have a finish that does not give the shortest leg back.
    Interim(Routes),
}

/// The best routes of a flight.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct Routes {
    /// The best route with at most 5 turnpoints between the start and the
    /// finish, as in WeGlide Free and OLC Classic.
    ///
    /// `None` only if the flight has no fixes.
    pub free_5_turnpoints: Option<Route>,
    /// The best route with at most 3 turnpoints between the start and the
    /// finish, as in the DMSt.
    ///
    /// `None` only if the flight has no fixes.
    pub free_3_turnpoints: Option<Route>,
    /// The best out-and-return.
    ///
    /// `None` only if the flight has no fixes.
    pub out_and_return: Option<OutAndReturn>,
}

/// A free distance route that obeys the [rules](ContestOptimizer#rules) of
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

/// An out-and-return that obeys the [rules](ContestOptimizer#out-and-return) of
/// [`ContestOptimizer`].
#[derive(Clone, Debug, PartialEq)]
pub struct OutAndReturn {
    distance: f64,
    start: RoutePoint,
    turnpoint: RoutePoint,
    finish: RoutePoint,
}

impl OutAndReturn {
    /// Returns two times the length of the longer leg in meters.
    ///
    /// One leg goes from the start to the turnpoint, and the other one from the
    /// turnpoint to the finish.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Returns the start.
    pub fn start(&self) -> RoutePoint {
        self.start
    }

    /// Returns the turnpoint, which can be the same fix as the start or the
    /// finish.
    pub fn turnpoint(&self) -> RoutePoint {
        self.turnpoint
    }

    /// Returns the finish.
    pub fn finish(&self) -> RoutePoint {
        self.finish
    }
}

/// A start, turnpoint, or finish of a route.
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
    use crate::testing::oracle::Oracle;
    use crate::testing::{Rng, fix, traces};
    use claims::{assert_ge, assert_le, assert_matches, assert_none, assert_some};

    fn indices(route: &Route) -> Vec<usize> {
        route.points().iter().map(|point| point.index).collect()
    }

    #[test]
    fn no_fixes() {
        let routes = ContestOptimizer::new().solve();
        assert_none!(routes.free_5_turnpoints);
        assert_none!(routes.free_3_turnpoints);
        assert_none!(routes.out_and_return);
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
        let route = assert_some!(routes.out_and_return);
        assert_eq!(route.distance(), 0.);
        let points = [route.start(), route.turnpoint(), route.finish()];
        assert_eq!(points.map(|point| point.index), [0; 3]);
    }

    #[test]
    fn out_and_return() {
        // The finish is 111 m north of the start.
        let fixes = [
            fix(50., 6., 1000),
            fix(50.5, 6., 1000),
            fix(50.25, 6.6, 1000),
            fix(50.001, 6., 1000),
        ];
        let mut optimizer = ContestOptimizer::new();
        for fix in fixes {
            optimizer.push(fix);
        }
        let routes = optimizer.solve();

        let route = assert_some!(routes.out_and_return);
        let points = [route.start(), route.turnpoint(), route.finish()];
        assert_eq!(points.map(|point| point.index), [0, 1, 3]);
        assert_eq!(points.map(|point| point.fix), [0, 1, 3].map(|i| fixes[i]));
        assert_le!((route.distance() - 111_233.878).abs(), 0.001);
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
            let routes = [(routes.free_5_turnpoints, 6), (routes.free_3_turnpoints, 4)];
            for (route, max_legs) in routes {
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

    #[test]
    fn solve_while_continues_an_interrupted_calculation() {
        let mut optimizer = ContestOptimizer::new();
        assert_matches!(optimizer.solve_while(|| false), Solution::Final(_));
        optimizer.push(fix(50., 6., 1000));
        optimizer.push(fix(51., 6., 1000));

        let Solution::Interim(routes) = optimizer.solve_while(|| false) else {
            panic!("the calculation did not start");
        };
        assert_eq!(assert_some!(routes.free_5_turnpoints).distance(), 0.);

        let mut calls = 0;
        let solution = loop {
            let mut steps = 0..1;
            let solution = optimizer.solve_while(|| steps.next().is_some());
            calls += 1;
            if matches!(solution, Solution::Final(_)) {
                break solution;
            }
        };
        assert_ge!(calls, 2);
        assert_eq!(solution, Solution::Final(optimizer.solve()));
        assert_matches!(optimizer.solve_while(|| false), Solution::Final(_));
    }

    #[track_caller]
    fn distances(routes: &Routes) -> [f64; 2] {
        [&routes.free_5_turnpoints, &routes.free_3_turnpoints].map(|route| {
            let route = assert_some!(route.as_ref());
            let [start, finish] = [0, route.points().len() - 1].map(|i| route.points()[i]);
            assert_le!(start.fix.altitude(), finish.fix.altitude() + 999);
            assert!(indices(route).is_sorted_by(|a, b| a < b));
            route.distance()
        })
    }

    /// Interrupts the calculation after a random number of steps, adds fixes,
    /// and compares each result with the brute-force solver.
    fn check_interim_routes(rng: &mut Rng, name: &str, fixes: &[Fix]) {
        let oracle = Oracle::new(fixes);
        let mut optimizer = ContestOptimizer::new();
        let mut previous = [0.; 2];
        let mut n = 0;
        loop {
            while n < fixes.len() && rng.unit() < 0.5 {
                optimizer.push(fixes[n]);
                n += 1;
            }
            if n == 0 {
                continue;
            }

            let mut steps = 0..rng.index(60);
            let solution = optimizer.solve_while(|| steps.next().is_some());
            let (Solution::Final(routes) | Solution::Interim(routes)) = &solution;
            let current = distances(routes);
            let longest = [6, 4].map(|legs| oracle.longest_length(n, legs));
            let [five, three] = current;
            assert_ge!(five, three, "{name}: {n} fixes");
            for i in 0..2 {
                assert_ge!(current[i], previous[i], "{name}: {n} fixes");
                assert_le!(current[i], longest[i] + 1e-6, "{name}: {n} fixes");
                if matches!(solution, Solution::Final(_)) {
                    assert_ge!(current[i], longest[i] - 0.005, "{name}: {n} fixes");
                }
            }
            previous = current;
            if n == fixes.len() && matches!(solution, Solution::Final(_)) {
                return;
            }
        }
    }

    #[test]
    fn interim_routes() {
        for seed in 0..30 {
            let mut rng = Rng::new(seed);
            for (name, fixes) in traces::scenarios(seed, 60) {
                check_interim_routes(&mut rng, &name, &fixes);
            }
        }
    }

    /// The first fix more than 2,000 km away can arrive while a calculation is
    /// not complete.
    ///
    /// It changes stored values of the older fixes.
    #[test]
    fn interim_routes_with_jumps_over_the_whole_globe() {
        for seed in 0..30 {
            let mut rng = Rng::new(seed);
            for (name, fixes) in traces::scenarios(seed, 60) {
                let interval = 2 + rng.index(60);
                let fixes = traces::with_jumps(&mut rng, &fixes, interval);
                check_interim_routes(&mut rng, &name, &fixes);
            }
        }
    }
}
