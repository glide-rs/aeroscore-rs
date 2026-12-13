use crate::Fix;
use crate::closed::ClosedRoutes;
use crate::free::{FreeDistance, Turnpoints};
use crate::speed::{self, SpeedRoutes};
use thiserror::Error;

/// Finds the best contest routes of a flight while it is in progress.
///
/// These are the best free distance routes, the largest FAI triangle, the best
/// out-and-return, the straight line, the OLC Distance, and the best speed
/// routes.
///
/// Add each new fix with [`push()`](Self::push), in time order. The optimizer
/// keeps its results between calls. A calculation after each fix usually needs
/// about two times as much total time as one calculation for the complete
/// flight. On a difficult flight, it can need 15 times as much.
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
///   of the finish plus 1000 m. It does not apply to the [lines](#lines). The
///   [speed routes](#speed-routes) have a stricter rule.
/// - Distances are geodesics on the WGS84 ellipsoid. A geodesic is the shortest
///   line on its surface.
///
/// ## Free distance
///
/// The distance is the sum of the distances between consecutive points. The
/// number of turnpoints is limited. [`Routes`] contains the route with the
/// greatest distance for each limit.
///
/// ## Closed routes
///
/// The finish of an FAI triangle and of an out-and-return is at most 1,000 m
/// away from the start. This gap does not reduce the distance.
///
/// - **FAI triangle:** The route has three turnpoints. The distance is the
///   perimeter of the triangle between them, so the start can be on a leg. The
///   shortest leg has at least 28 % of the perimeter. From a perimeter of
///   500 km, it is also sufficient that the shortest leg has at least 25 % and
///   the longest leg at most 45 %. The best triangle has the greatest
///   perimeter.
/// - **Out-and-return:** The route has one turnpoint. The best route has the
///   longest leg from the start to the turnpoint. Its finish is the one with
///   the shortest leg back from the turnpoint. The distance is two times the
///   longer leg.
///
/// The distance of the out-and-return can become up to 2 km smaller after a new
/// fix, because the new finish can have a shorter leg back. If several legs to
/// a turnpoint have exactly the same greatest length, the optimizer can return
/// any of these routes. Their distances can also differ by up to 2 km, and the
/// result can depend on when the calculations occur.
///
/// ## Lines
///
/// A [`Line`] has no turnpoints. Its start and its finish can have any
/// altitude.
///
/// - **Straight line:** The longest line between any two fixes.
/// - **OLC Distance:** The longest line from the first fix of the flight.
///
/// ## Speed routes
///
/// The distance is the sum of the distances between consecutive points, and the
/// number of turnpoints is limited. There are two more rules:
///
/// - The time from the start to the finish is at most two hours.
/// - The altitude of the finish is not lower than the altitude of the start.
///
/// Each best route can be in another part of the flight.
///
/// # Accuracy, time, and memory
///
/// The free distances, the distances of the speed routes, and the perimeter of
/// the triangle in a [final](Solution::Final) result are within 1 m of the
/// greatest possible values. The same applies to the two lines, and to the leg
/// from the start to the turnpoint of the out-and-return.
///
/// A contest server can give a different result, for example if it uses another
/// altitude source or selects the route in a flat projection. WeGlide can give
/// up to approximately 2 km more for an out-and-return, because it sometimes
/// selects a finish with a longer leg back.
///
/// The calculation time depends on the flight and has no fixed limit. A
/// recorded flight of 10 hours with one fix for each second needs 0.4 to
/// 3 seconds on a desktop computer. A generated flight can need minutes or even
/// an hour if it has a very large number of routes with almost the same
/// distance. Use [`solve_while()`](Self::solve_while) to limit the time.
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
/// optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
/// optimizer.push(Fix::new(1800, 50.75, 6.92, 1410)?)?;
/// optimizer.push(Fix::new(3600, 50.41, 6.53, 980)?)?;
///
/// let routes = optimizer.solve();
/// let route = routes.free_5_turnpoints.ok_or("the flight has no fixes")?;
/// assert_eq!(route.distance().round(), 99_599.);
/// assert_eq!(route.points().len(), 3);
/// # Ok(())
/// # }
/// ```
pub struct ContestOptimizer {
    fixes: Vec<Fix>,
    closed: ClosedRoutes,
    free: FreeDistance,
    speed: Option<SpeedRoutes>,
    /// `true` if the last step was a part of the search for the speed routes.
    was_speed_step: bool,
}

impl ContestOptimizer {
    /// Creates an optimizer for a flight without fixes.
    pub fn new() -> Self {
        Self {
            speed: Some(SpeedRoutes::new()),
            ..Self::without_speed()
        }
    }

    /// Creates an optimizer that does not look for the speed routes.
    ///
    /// It needs less time and memory. [`Routes::speed_2_turnpoints`] and
    /// [`Routes::speed_3_turnpoints`] are always `None`.
    pub fn without_speed() -> Self {
        Self {
            fixes: Vec::new(),
            closed: ClosedRoutes::new(),
            free: FreeDistance::new(),
            speed: None,
            was_speed_step: false,
        }
    }

    /// Adds the next fix of the flight.
    ///
    /// The calculation of the routes occurs in [`solve()`](Self::solve) and
    /// [`solve_while()`](Self::solve_while), not in this function. At most one
    /// call for each flight needs some milliseconds: the first one with a fix
    /// more than 2,000 km from the first fix of the flight. The optimizer then
    /// updates stored values.
    ///
    /// # Errors
    ///
    /// Returns [`FixOutOfOrder`] if the fix is older than the previous one. The
    /// optimizer then does not use the fix and does not count it in
    /// [`RoutePoint::index`]. Two fixes can have the same time.
    pub fn push(&mut self, fix: Fix) -> Result<(), FixOutOfOrder> {
        if let Some(previous) = self.fixes.last()
            && fix.time() < previous.time()
        {
            return Err(FixOutOfOrder {
                time: fix.time(),
                previous: previous.time(),
            });
        }
        self.fixes.push(fix);
        self.closed.push(fix);
        self.free.push(fix);
        if let Some(speed) = &mut self.speed {
            speed.push(fix);
        }
        Ok(())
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
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut optimizer = ContestOptimizer::new();
    /// optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    /// optimizer.push(Fix::new(1800, 50.75, 6.92, 1410)?)?;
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
        let is_speed_final = self.speed.as_ref().is_none_or(SpeedRoutes::is_final);
        self.closed.is_final() && self.free.is_final() && is_speed_final
    }

    /// Does one small part of the calculation.
    ///
    /// The closed routes usually need much less time than the others, so they
    /// come first. The other two searches take turns, because each one can need
    /// minutes on some flights.
    fn step(&mut self) {
        if !self.closed.is_final() {
            self.closed.step();
            return;
        }
        let is_speed_turn = !self.was_speed_step || self.free.is_final();
        self.was_speed_step = false;
        match &mut self.speed {
            Some(speed) if is_speed_turn && !speed.is_final() => {
                speed.step();
                self.was_speed_step = true;
            }
            _ => self.free.step(),
        }
    }

    fn routes(&self) -> Routes {
        let free = |turnpoints| self.route(self.free.longest(turnpoints));
        let speed = |turnpoints| self.route(self.speed.as_ref()?.longest(turnpoints));
        Routes {
            free_5_turnpoints: free(Turnpoints::Five),
            free_3_turnpoints: free(Turnpoints::Three),
            triangle: self.triangle(),
            out_and_return: self.out_and_return(),
            straight_line: self.free.straight_line().map(|line| self.line(line)),
            olc_distance: self.olc_distance(),
            speed_2_turnpoints: speed(speed::Turnpoints::Two),
            speed_3_turnpoints: speed(speed::Turnpoints::Three),
        }
    }

    fn triangle(&self) -> Option<Triangle> {
        let (distance, indices) = self.closed.triangle()?;
        let [start, a, b, c, finish] = indices.map(|index| self.point(index));
        Some(Triangle {
            distance,
            start,
            turnpoints: [a, b, c],
            finish,
        })
    }

    fn out_and_return(&self) -> Option<OutAndReturn> {
        if self.fixes.is_empty() {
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

    fn olc_distance(&self) -> Option<Line> {
        let has_fixes = !self.fixes.is_empty();
        has_fixes.then(|| self.line(self.free.olc_distance()))
    }

    fn line(&self, (distance, indices): (f64, [usize; 2])) -> Line {
        let [start, finish] = indices.map(|index| self.point(index));
        Line {
            distance,
            start,
            finish,
        }
    }

    fn point(&self, index: usize) -> RoutePoint {
        let fix = self.fixes[index];
        RoutePoint { index, fix }
    }

    fn route(&self, (distance, indices): (f64, impl Iterator<Item = usize>)) -> Option<Route> {
        if self.fixes.is_empty() {
            return None;
        }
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

/// The error of [`ContestOptimizer::push()`] for a fix that is older than the
/// previous one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Error)]
#[error("fix out of order: {time} s is before {previous} s")]
pub struct FixOutOfOrder {
    time: i32,
    previous: i32,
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
///
/// [`ContestOptimizer`] describes the rules for each one.
///
/// # Scores
///
/// [`weglide()`](Self::weglide), [`dmst_free()`](Self::dmst_free), and
/// [`olc_plus()`](Self::olc_plus) combine the routes into the scores of the
/// online contests. [`weglide_speed()`](Self::weglide_speed),
/// [`dmst_speed()`](Self::dmst_speed), and [`speed_olc()`](Self::speed_olc)
/// return the scores for the speed. All scores contain *raw points*: they are
/// not rounded, and they do not include the handicap of the aircraft or a
/// minimum score.
///
/// For a flight with several sections without engine use, compare the points of
/// the sections for each score.
///
/// ```
/// use aeroscore::{AreaBonus, ContestOptimizer, Fix};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut optimizer = ContestOptimizer::new();
/// optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
/// optimizer.push(Fix::new(1800, 50.75, 6.92, 1410)?)?;
/// optimizer.push(Fix::new(3600, 50.82, 6.18, 980)?)?;
///
/// let score = optimizer.solve().weglide().ok_or("the flight has no fixes")?;
/// assert_eq!(score.points().round(), 127.);
/// assert!(matches!(score.area_bonus(), AreaBonus::OutAndReturn(_)));
/// # Ok(())
/// # }
/// ```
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
    /// The largest FAI triangle.
    ///
    /// `None` if the flight has no valid triangle. A triangle with a perimeter
    /// below 1 m can also be missing.
    pub triangle: Option<Triangle>,
    /// The best out-and-return.
    ///
    /// `None` only if the flight has no fixes.
    pub out_and_return: Option<OutAndReturn>,
    /// The longest line between any two fixes.
    ///
    /// `None` if the flight has fewer than two fixes, or if an
    /// [interim](Solution::Interim) result does not have a line yet.
    pub straight_line: Option<Line>,
    /// The longest line from the first fix to any fix, as in the OLC Distance.
    ///
    /// `None` only if the flight has no fixes.
    pub olc_distance: Option<Line>,
    /// The best speed route with at most 2 turnpoints between the start and the
    /// finish, as in WeGlide Speed and in the DMSt speed score.
    ///
    /// `None` only if the flight has no fixes, or if the optimizer is
    /// [without speed routes](ContestOptimizer::without_speed()).
    pub speed_2_turnpoints: Option<Route>,
    /// The best speed route with at most 3 turnpoints between the start and the
    /// finish, as in Speed-OLC.
    ///
    /// `None` only if the flight has no fixes, or if the optimizer is
    /// [without speed routes](ContestOptimizer::without_speed()).
    pub speed_3_turnpoints: Option<Route>,
}

/// A free distance route or a [speed route](ContestOptimizer#speed-routes) that
/// obeys the [rules](ContestOptimizer#rules) of [`ContestOptimizer`].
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

/// An FAI triangle that obeys the [rules](ContestOptimizer#closed-routes) of
/// [`ContestOptimizer`].
#[derive(Clone, Debug, PartialEq)]
pub struct Triangle {
    distance: f64,
    start: RoutePoint,
    turnpoints: [RoutePoint; 3],
    finish: RoutePoint,
}

impl Triangle {
    /// Returns the perimeter of the triangle in meters.
    ///
    /// This is the sum of the three distances between the turnpoints. The start
    /// and the finish have no effect on it.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Returns the start, which can be the same fix as the first turnpoint.
    pub fn start(&self) -> RoutePoint {
        self.start
    }

    /// Returns the corners of the triangle in time order.
    ///
    /// They are three different fixes.
    pub fn turnpoints(&self) -> &[RoutePoint; 3] {
        &self.turnpoints
    }

    /// Returns the finish, which can be the same fix as the last turnpoint.
    pub fn finish(&self) -> RoutePoint {
        self.finish
    }
}

/// An out-and-return that obeys the [rules](ContestOptimizer#closed-routes) of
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

/// A route without turnpoints, as described for the
/// [lines](ContestOptimizer#lines) of [`ContestOptimizer`].
///
/// The 1000 m rule does not apply to it.
#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    distance: f64,
    start: RoutePoint,
    finish: RoutePoint,
}

impl Line {
    /// Returns the distance between the start and the finish in meters.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Returns the start.
    pub fn start(&self) -> RoutePoint {
        self.start
    }

    /// Returns the finish.
    ///
    /// It is the same fix as the start only if the OLC Distance is 0.
    pub fn finish(&self) -> RoutePoint {
        self.finish
    }
}

/// A start, turnpoint, or finish of a route.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoutePoint {
    /// The index of the fix in the order of the successful calls of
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
    use crate::testing::{Rng, fix, near_ties, traces};
    use claims::{
        assert_err, assert_ge, assert_le, assert_matches, assert_none, assert_ok, assert_some,
    };

    fn indices(route: &Route) -> Vec<usize> {
        route.points().iter().map(|point| point.index).collect()
    }

    /// Returns the indices of the start and the finish.
    fn ends(line: &Line) -> [usize; 2] {
        [line.start(), line.finish()].map(|point| point.index)
    }

    #[test]
    fn no_fixes() {
        let routes = ContestOptimizer::new().solve();
        assert_none!(routes.free_5_turnpoints);
        assert_none!(routes.free_3_turnpoints);
        assert_none!(routes.triangle);
        assert_none!(routes.out_and_return);
        assert_none!(routes.straight_line);
        assert_none!(routes.olc_distance);
        assert_none!(routes.speed_2_turnpoints);
        assert_none!(routes.speed_3_turnpoints);
    }

    #[test]
    fn one_fix() {
        let mut optimizer = ContestOptimizer::new();
        optimizer.push(fix(50., 6., 200)).unwrap();
        let routes = optimizer.solve();
        for route in [
            routes.free_5_turnpoints,
            routes.free_3_turnpoints,
            routes.speed_2_turnpoints,
            routes.speed_3_turnpoints,
        ] {
            let route = assert_some!(route);
            assert_eq!(route.distance(), 0.);
            assert_eq!(indices(&route), [0]);
        }
        assert_none!(routes.triangle);
        let route = assert_some!(routes.out_and_return);
        assert_eq!(route.distance(), 0.);
        let points = [route.start(), route.turnpoint(), route.finish()];
        assert_eq!(points.map(|point| point.index), [0; 3]);
        assert_none!(routes.straight_line);
        let line = assert_some!(routes.olc_distance);
        assert_eq!(line.distance(), 0.);
        assert_eq!(ends(&line), [0, 0]);
    }

    #[test]
    fn fix_out_of_order() {
        let fix_at = |time| Fix::new(time, 50., 6., 200).unwrap();
        let mut optimizer = ContestOptimizer::new();
        assert_ok!(optimizer.push(fix_at(-10)));
        assert_ok!(optimizer.push(fix_at(60)));
        assert_ok!(optimizer.push(fix_at(60)));

        let message = assert_err!(optimizer.push(fix_at(59))).to_string();
        assert_eq!(message, "fix out of order: 59 s is before 60 s");

        // The fix at 59 s has no index.
        let last = Fix::new(60, 51., 6., 200).unwrap();
        assert_ok!(optimizer.push(last));
        let finish = assert_some!(optimizer.solve().olc_distance).finish();
        assert_eq!((finish.index, finish.fix), (3, last));
    }

    #[test]
    fn lines_between_fixes_at_one_place() {
        let mut optimizer = ContestOptimizer::new();
        for _ in 0..3 {
            optimizer.push(fix(50., 6., 200)).unwrap();
        }
        let routes = optimizer.solve();
        let line = assert_some!(routes.straight_line);
        assert_eq!(line.distance(), 0.);
        assert_eq!(ends(&line), [0, 1]);
        assert_eq!(assert_some!(routes.olc_distance).distance(), 0.);
    }

    /// The 1000 m rule does not permit these lines as free distance routes.
    #[test]
    fn lines_with_any_altitudes() {
        let fixes = [
            fix(0., 179., 500),
            fix(0., 178., i32::MAX),
            fix(0., -179., i32::MIN),
            fix(0., 179.5, 500),
        ];
        let mut optimizer = ContestOptimizer::new();
        for fix in fixes {
            optimizer.push(fix).unwrap();
        }
        let routes = optimizer.solve();

        let lines = [
            (routes.straight_line, [1, 2], 333_958.472),
            (routes.olc_distance, [0, 2], 222_638.982),
        ];
        for (line, expected, distance) in lines {
            let line = assert_some!(line);
            assert_eq!(ends(&line), expected);
            let points = [line.start(), line.finish()];
            assert_eq!(points.map(|point| point.fix), expected.map(|i| fixes[i]));
            assert_le!((line.distance() - distance).abs(), 0.001);
        }
    }

    #[test]
    fn closed_routes() {
        // The finish is 111 m north of the start.
        let fixes = [
            fix(50., 6., 1000),
            fix(50.5, 6., 1000),
            fix(50.25, 6.6, 1000),
            fix(50.001, 6., 1000),
        ];
        let mut optimizer = ContestOptimizer::new();
        for fix in fixes {
            optimizer.push(fix).unwrap();
        }
        let routes = optimizer.solve();

        let triangle = assert_some!(routes.triangle);
        let [a, b, c] = *triangle.turnpoints();
        let points = [triangle.start(), a, b, c, triangle.finish()];
        assert_eq!(points.map(|point| point.index), [0, 0, 1, 2, 3]);
        assert_eq!(
            points.map(|point| point.fix),
            [0, 0, 1, 2, 3].map(|i| fixes[i])
        );
        assert_le!((triangle.distance() - 157_687.588).abs(), 0.001);

        let route = assert_some!(routes.out_and_return);
        let points = [route.start(), route.turnpoint(), route.finish()];
        assert_eq!(points.map(|point| point.index), [0, 1, 3]);
        assert_eq!(points.map(|point| point.fix), [0, 1, 3].map(|i| fixes[i]));
        assert_le!((route.distance() - 111_233.878).abs(), 0.001);
    }

    #[test]
    fn speed_routes() {
        // The first fix is one second too early for a route to the last one.
        let fixes = [
            (0, 4., 500),
            (1800, 1., 2000),
            (3600, 0., 499),
            (5400, 1., 501),
            (7200, 0., 501),
            (7201, 5., 2000),
        ]
        .map(|(time, longitude, altitude)| Fix::new(time, 0., longitude, altitude).unwrap());
        let mut optimizer = ContestOptimizer::new();
        for fix in fixes {
            optimizer.push(fix).unwrap();
        }
        let routes = optimizer.solve();

        let two = assert_some!(routes.speed_2_turnpoints);
        assert_eq!(indices(&two), [2, 3, 4, 5]);
        assert_le!((two.distance() - 779_236.4).abs(), 1.);
        let three = assert_some!(routes.speed_3_turnpoints);
        assert_eq!(indices(&three), [1, 2, 3, 4, 5]);
        assert_le!((three.distance() - 890_555.9).abs(), 1.);
        for point in three.points() {
            assert_eq!(point.fix, fixes[point.index]);
        }
    }

    #[test]
    fn without_speed_routes() {
        let [mut with_speed, mut without_speed] =
            [ContestOptimizer::new(), ContestOptimizer::without_speed()];
        for (_, fixes) in traces::scenarios(0, 60) {
            for optimizer in [&mut with_speed, &mut without_speed] {
                for &fix in &fixes {
                    optimizer.push(fix).unwrap();
                }
            }
            let Solution::Final(routes) = without_speed.solve_while(|| true) else {
                panic!("the calculation is not complete");
            };
            let expected = Routes {
                speed_2_turnpoints: None,
                speed_3_turnpoints: None,
                ..with_speed.solve()
            };
            assert_eq!(routes, expected);
        }
    }

    /// The free distance is slow on this flight. It must not delay the speed
    /// routes, and they must not delay the free distance.
    #[test]
    fn searches_take_turns() {
        let mut optimizer = ContestOptimizer::new();
        for fix in near_ties::zigzag(2_000, 1_500) {
            optimizer.push(fix).unwrap();
        }
        let is_final = |optimizer: &ContestOptimizer| {
            let speed = optimizer.speed.as_ref().map(SpeedRoutes::is_final);
            [Some(optimizer.free.is_final()), speed]
        };
        while is_final(&optimizer)[1] == Some(false) {
            optimizer.step();
        }
        assert_eq!(is_final(&optimizer), [Some(false), Some(true)]);
        let route = assert_some!(optimizer.routes().free_5_turnpoints);
        assert_ge!(route.distance(), 1000.);
    }

    #[test]
    fn routes_grow_with_the_flight() {
        let mut optimizer = ContestOptimizer::new();
        let fixes: Vec<_> = (0..8)
            .map(|i| fix(50. + f64::from(i % 2), 6., 1000 - i))
            .collect();
        for (i, &fix) in fixes.iter().enumerate() {
            optimizer.push(fix).unwrap();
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
        optimizer.push(fix(50., 6., 1000)).unwrap();
        optimizer.push(fix(51., 6., 1000)).unwrap();

        let Solution::Interim(routes) = optimizer.solve_while(|| false) else {
            panic!("the calculation did not start");
        };
        assert_eq!(assert_some!(routes.free_5_turnpoints).distance(), 0.);
        assert_none!(routes.straight_line);
        assert_eq!(assert_some!(routes.olc_distance).distance(), 0.);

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
                optimizer.push(fixes[n]).unwrap();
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
