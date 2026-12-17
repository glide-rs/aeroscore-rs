use crate::closed::ClosedRoutes;
use crate::free::{FreeDistance, Projection, Turnpoints};
use crate::geodesic::Ellipsoid;
use crate::glide_path::GlidePath;
use crate::speed::{self, SpeedRoutes};
use crate::{
    ClosingRoute, ClosingRoutes, FinalGlide, Fix, ProjectedPoint, ProjectedRoute, ProjectedRoutes,
    RouteSet,
};
use std::fmt;
use thiserror::Error;

/// Finds the best contest routes of a flight while it is in progress.
///
/// These are the best free distance routes, the largest FAI triangle, the best
/// out-and-return, the straight line, the OLC Distance, and the best speed
/// routes. A [`RouteSet`] selects the ones that the caller needs. Fewer routes
/// usually need less time.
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
/// - **1000 m rule:** The altitude of the start must be at most 1000 m above the
///   altitude of the finish. It does not apply to the [OLC Distance](#lines).
///   The [speed routes](#speed-routes) have a stricter rule.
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
/// A [`Line`] has no turnpoints.
///
/// - **Straight line:** The longest line between any two fixes that obeys the
///   1000 m rule.
/// - **OLC Distance:** The longest line from the first fix of the flight. The
///   start and the finish can have any altitude. The [rules of the OLC] have no
///   altitude condition for this distance, and the OLC scores flights with a
///   larger loss.
///
/// [rules of the OLC]: https://www.onlinecontest.org/olc-3.0/segelflugszene/cms.html?url=rules_overview%2Fb2_en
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
/// selects a finish with a longer leg back. It also published straight lines
/// that break the 1000 m rule.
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
/// use aeroscore::{ContestOptimizer, Fix, RouteSet};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut optimizer = ContestOptimizer::new(RouteSet::FREE_5_TURNPOINTS);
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
    selected: RouteSet,
    fixes: Vec<Fix>,
    // Each search is `None` if the caller did not select any of its routes.
    closed: Option<ClosedRoutes>,
    free: Option<FreeDistance>,
    speed: Option<SpeedRoutes>,
    /// `true` if the last step was a part of the search for the speed routes.
    was_speed_step: bool,
    /// `None` until the first projection.
    projection: Option<Projection>,
}

impl ContestOptimizer {
    /// Creates an optimizer that looks only for the given routes.
    ///
    /// The selection cannot change later. All other routes are always `None` in
    /// the [results](Routes), and so is each score that needs one of them.
    ///
    /// # Examples
    ///
    /// ```
    /// use aeroscore::{ContestOptimizer, Fix, RouteSet};
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut optimizer = ContestOptimizer::new(RouteSet::WEGLIDE | RouteSet::DMST_FREE);
    /// optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    ///
    /// let routes = optimizer.solve();
    /// assert!(routes.weglide().is_some());
    /// assert!(routes.dmst_free().is_some());
    /// assert!(routes.olc_plus().is_none());
    /// # Ok(())
    /// # }
    /// ```
    pub fn new(routes: RouteSet) -> Self {
        let closed = RouteSet::TRIANGLE | RouteSet::OUT_AND_RETURN;
        let speed = RouteSet::SPEED_2_TURNPOINTS | RouteSet::SPEED_3_TURNPOINTS;
        let free = RouteSet::FREE_5_TURNPOINTS
            | RouteSet::FREE_3_TURNPOINTS
            | RouteSet::STRAIGHT_LINE
            | RouteSet::OLC_DISTANCE;
        Self {
            selected: routes,
            fixes: Vec::new(),
            closed: routes.intersects(closed).then(|| ClosedRoutes::new(routes)),
            free: routes.intersects(free).then(|| FreeDistance::new(routes)),
            speed: routes.intersects(speed).then(|| SpeedRoutes::new(routes)),
            was_speed_step: false,
            projection: None,
        }
    }

    /// Creates an optimizer that looks for [all routes](RouteSet::ALL).
    pub fn all() -> Self {
        Self::new(RouteSet::ALL)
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
        if let Some(closed) = &mut self.closed {
            closed.push(fix);
        }
        if let Some(free) = &mut self.free {
            free.push(fix);
        }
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
    /// let mut optimizer = ContestOptimizer::all();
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

    /// Returns the best routes if the glider now flies home.
    ///
    /// The result contains the [free distance](Self#free-distance) routes that
    /// the caller selected. A projected route can finish at each point of the
    /// way home, so a route with a high start can finish before the glider is
    /// too low. It is never shorter than the best route so far.
    ///
    /// This function first completes the calculation of [`solve()`](Self::solve)
    /// and blocks until the projection is complete. The projection does not
    /// change the results of the other functions.
    ///
    /// Call this function again after each new fix, with the current glide ratio
    /// and arrival altitude. The optimizer keeps the values that do not depend
    /// on the plan, so this is also fast if the plan changes each time.
    ///
    /// # Accuracy, time, and memory
    ///
    /// The distance is at least as long as the best route that finishes at home,
    /// or at a point of the way home with a multiple of 100 m as its altitude,
    /// within 1 m. If the glider arrives above the arrival altitude, the
    /// altitude at home counts as rounded down to a multiple of 100 m. The
    /// optimizer also finds most of the better finishes between these points. A
    /// route can still be some kilometers shorter than the best possible one.
    /// The result for the same fixes can thus depend on earlier projections,
    /// because each search begins with the turnpoints of the previous one.
    ///
    /// Most calls after a new fix take less than 0.1 ms on a desktop computer.
    /// A change in the altitude at home can change which starts are valid.
    /// The optimizer may then have to search the whole flight again. Use
    /// [`project_while()`](Self::project_while) to limit the time for one call.
    ///
    /// The projections add at most 35 MB for a flight with 54,000 fixes, and
    /// usually less than 15 MB. An optimizer without projections needs no
    /// additional time or memory.
    ///
    /// # Examples
    ///
    /// ```
    /// use aeroscore::{ContestOptimizer, FinalGlide, Fix, ProjectedPoint, RouteSet};
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut optimizer = ContestOptimizer::new(RouteSet::FREE_5_TURNPOINTS);
    /// optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    /// optimizer.push(Fix::new(3600, 50.75, 6.92, 1410)?)?;
    ///
    /// // Arrive at 400 m with a glide ratio of 40
    /// let glide = FinalGlide::new(50.82, 6.18, 400, 40.)?;
    /// let projected = optimizer.project(glide);
    /// assert_eq!(projected.level_distance().round(), 12_364.);
    ///
    /// let route = projected.free_5_turnpoints.ok_or("the flight has no fixes")?;
    /// assert_eq!(route.distance().round(), 105_527.);
    /// assert!(matches!(route.points()[2], ProjectedPoint::Glide(_)));
    /// # Ok(())
    /// # }
    /// ```
    pub fn project(&mut self, glide: FinalGlide) -> ProjectedRoutes {
        let (Solution::Final(routes) | Solution::Interim(routes)) =
            self.project_while(glide, || true);
        routes
    }

    /// Returns the best known routes of [`project()`](Self::project) when the
    /// calculation is complete or when `keep_going` returns `false`.
    ///
    /// `keep_going` has the same meaning as for
    /// [`solve_while()`](Self::solve_while). The optimizer first completes the
    /// routes of [`solve()`](Self::solve), and then the projection.
    ///
    /// [Interim](Solution::Interim) routes obey all rules for this plan, but
    /// longer routes can exist. They are not shorter than the free distance
    /// routes that are already known.
    ///
    /// The next call with the same plan continues the projection. A new plan or
    /// a new fix restarts it, but the optimizer keeps most of the completed work.
    ///
    /// # Examples
    ///
    /// ```
    /// use aeroscore::{ContestOptimizer, FinalGlide, Fix, Solution};
    /// use std::time::{Duration, Instant};
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut optimizer = ContestOptimizer::all();
    /// optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    /// optimizer.push(Fix::new(3600, 50.75, 6.92, 1410)?)?;
    ///
    /// let glide = FinalGlide::new(50.82, 6.18, 400, 40.)?;
    /// let deadline = Instant::now() + Duration::from_millis(20);
    /// match optimizer.project_while(glide, || Instant::now() < deadline) {
    ///     Solution::Final(routes) => println!("{routes:?}"),
    ///     Solution::Interim(routes) => println!("{routes:?} or longer"),
    /// }
    /// # Ok(())
    /// # }
    /// ```
    pub fn project_while(
        &mut self,
        glide: FinalGlide,
        mut keep_going: impl FnMut() -> bool,
    ) -> Solution<ProjectedRoutes> {
        let routes = RouteSet::FREE_5_TURNPOINTS | RouteSet::FREE_3_TURNPOINTS;
        let has_routes = self.selected.intersects(routes) && !self.fixes.is_empty();
        if has_routes && let Some(free) = &self.free {
            let projection = self.projection.get_or_insert_default();
            projection.prepare(free, glide);
        }
        loop {
            let is_final = self.is_final();
            let is_projected = self.projection.as_ref().is_none_or(Projection::is_final);
            if is_final && is_projected {
                return Solution::Final(self.projected_routes(glide));
            }
            if !keep_going() {
                return Solution::Interim(self.projected_routes(glide));
            }
            if !is_final {
                self.step();
            } else if let (Some(free), Some(projection)) = (&mut self.free, &mut self.projection) {
                projection.step(free);
            }
        }
    }

    /// Returns the closed routes that the glider can still complete if it now
    /// flies back to their start.
    ///
    /// The result contains the [closed routes](Self#closed-routes) that the
    /// caller selected, but only if they are better than the ones of
    /// [`solve()`](Self::solve). All turnpoints are recorded fixes. The last one
    /// can be the last fix of the flight.
    ///
    /// - **FAI triangle:** The largest triangle of all fixes. Each fix up to the
    ///   first turnpoint can be the start. The result has the one that is
    ///   nearest to the last fix.
    /// - **Out-and-return:** The route with the longest leg between two fixes.
    ///   This leg determines the start.
    ///
    /// If the glider was at the place of the start several times, the result has
    /// the fix with the lowest altitude.
    ///
    /// This function ignores the current altitude of the glider.
    /// [`ClosingRoute::min_finish_altitude()`] returns the lowest altitude that
    /// the 1000 m rule permits for the finish. The caller decides if the glider
    /// can arrive there at this altitude, and if this is safe.
    ///
    /// This function first completes the search for the closed routes of
    /// [`solve()`](Self::solve), but not the searches for the other routes. It
    /// blocks until the calculation is complete. It does not change the results
    /// of the other functions.
    ///
    /// # Accuracy, time, and memory
    ///
    /// The triangle is at most 1 m smaller than the largest one. The leg of the
    /// out-and-return is the longest one.
    ///
    /// A call after each fix of a recorded flight with up to 54,000 fixes needs
    /// at most 1.5 seconds in total on a desktop computer. Most calls need less
    /// than 0.05 ms. The additional memory is usually less than 0.1 MB.
    ///
    /// # Examples
    ///
    /// ```
    /// use aeroscore::{ContestOptimizer, Fix, RouteSet};
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut optimizer = ContestOptimizer::new(RouteSet::TRIANGLE);
    /// optimizer.push(Fix::new(0, 50.82, 6.18, 1250)?)?;
    /// optimizer.push(Fix::new(1800, 50.75, 6.92, 1410)?)?;
    /// optimizer.push(Fix::new(3600, 50.41, 6.53, 980)?)?;
    ///
    /// let triangle = optimizer.project_closing().triangle.ok_or("no triangle")?;
    /// assert_eq!(triangle.distance().round(), 151_500.);
    /// assert_eq!(triangle.start().index, 0);
    /// assert_eq!(triangle.distance_to_start().round(), 51_902.);
    /// assert_eq!(triangle.bearing_to_start().round(), 332.);
    /// assert_eq!(triangle.min_finish_altitude(), 250);
    /// # Ok(())
    /// # }
    /// ```
    pub fn project_closing(&mut self) -> ClosingRoutes {
        let (Solution::Final(routes) | Solution::Interim(routes)) =
            self.project_closing_while(|| true);
        routes
    }

    /// Returns the best known routes of
    /// [`project_closing()`](Self::project_closing) when the calculation is
    /// complete or when `keep_going` returns `false`.
    ///
    /// `keep_going` has the same meaning as for
    /// [`solve_while()`](Self::solve_while), and the next call also continues the
    /// calculation. New fixes do not restart it.
    ///
    /// Better routes than the [interim](Solution::Interim) ones can exist. An
    /// interim route can also be one that the glider has already completed.
    pub fn project_closing_while(
        &mut self,
        mut keep_going: impl FnMut() -> bool,
    ) -> Solution<ClosingRoutes> {
        while let Some(closed) = &mut self.closed
            && !closed.is_projected()
        {
            if !keep_going() {
                return Solution::Interim(self.closing_routes());
            }
            closed.step_projection();
        }
        Solution::Final(self.closing_routes())
    }

    fn is_final(&self) -> bool {
        self.closed.as_ref().is_none_or(ClosedRoutes::is_final)
            && self.free.as_ref().is_none_or(FreeDistance::is_final)
            && self.speed.as_ref().is_none_or(SpeedRoutes::is_final)
    }

    /// Does one small part of the calculation.
    ///
    /// The closed routes usually need much less time than the others, so they
    /// come first. The other two searches take turns, because each one can need
    /// minutes on some flights.
    fn step(&mut self) {
        if let Some(closed) = &mut self.closed
            && !closed.is_final()
        {
            closed.step();
            return;
        }
        let free = self.free.as_mut().filter(|free| !free.is_final());
        let speed = self.speed.as_mut().filter(|speed| !speed.is_final());
        let is_speed_turn = !self.was_speed_step || free.is_none();
        self.was_speed_step = false;
        match (free, speed) {
            (_, Some(speed)) if is_speed_turn => {
                speed.step();
                self.was_speed_step = true;
            }
            (Some(free), _) => free.step(),
            (None, _) => {}
        }
    }

    fn routes(&self) -> Routes {
        Routes {
            selected: self.selected,
            free_5_turnpoints: self.free_distance(Turnpoints::Five),
            free_3_turnpoints: self.free_distance(Turnpoints::Three),
            triangle: self.triangle(),
            out_and_return: self.out_and_return(),
            straight_line: self.straight_line(),
            olc_distance: self.olc_distance(),
            speed_2_turnpoints: self.speed_route(speed::Turnpoints::Two),
            speed_3_turnpoints: self.speed_route(speed::Turnpoints::Three),
        }
    }

    /// Returns a search if the caller selected the route and if there is at
    /// least one fix.
    fn search<'a, T>(&self, search: &'a Option<T>, route: RouteSet) -> Option<&'a T> {
        let has_route = self.selected.contains(route) && !self.fixes.is_empty();
        search.as_ref().filter(|_| has_route)
    }

    fn free_distance(&self, turnpoints: Turnpoints) -> Option<Route> {
        let search = self.search(&self.free, turnpoints.route())?;
        Some(self.route(search.longest(turnpoints)))
    }

    fn projected_routes(&self, glide: FinalGlide) -> ProjectedRoutes {
        let level_distance = match self
            .projection
            .as_ref()
            .and_then(Projection::level_distance)
        {
            Some(distance) => distance,
            None => self.fixes.last().map_or(0., |&last| {
                GlidePath::new(&Ellipsoid::wgs84(), last, glide).level_distance()
            }),
        };
        ProjectedRoutes {
            glide,
            level_distance,
            free_5_turnpoints: self.projected_free_distance(Turnpoints::Five),
            free_3_turnpoints: self.projected_free_distance(Turnpoints::Three),
        }
    }

    fn projected_free_distance(&self, turnpoints: Turnpoints) -> Option<ProjectedRoute> {
        let free = self.search(&self.free, turnpoints.route())?;
        let longest = self
            .projection
            .as_ref()
            .and_then(|projection| projection.longest(free, turnpoints));
        let Some((distance, indices, finish)) = longest else {
            let real = self.route(free.longest(turnpoints));
            let points = real.points.into_iter().map(ProjectedPoint::Recorded);
            return Some(ProjectedRoute {
                distance: real.distance,
                points: points.collect(),
            });
        };
        let Route { points, .. } = self.route((distance, indices));
        let finish = ProjectedPoint::Glide(finish.fix.into());
        let points = points.into_iter().map(ProjectedPoint::Recorded);
        Some(ProjectedRoute {
            distance,
            points: points.chain([finish]).collect(),
        })
    }

    fn closing_routes(&self) -> ClosingRoutes {
        let closed = self.closed.as_ref();
        let triangle = closed.and_then(ClosedRoutes::open_triangle);
        let out_and_return = closed.and_then(ClosedRoutes::open_out_and_return);
        ClosingRoutes {
            triangle: triangle.map(|route| self.closing_route(route)),
            out_and_return: out_and_return.map(|route| self.closing_route(route)),
        }
    }

    /// `indices` are the start and the turnpoints.
    fn closing_route<const N: usize>(
        &self,
        (distance, indices): (f64, [usize; N]),
    ) -> ClosingRoute {
        let points = indices.map(|index| self.point(index));
        let start = points[0];
        let last = &self.fixes[self.fixes.len() - 1];
        let (distance_to_start, azimuth) =
            Ellipsoid::wgs84().distance_and_azimuth(last, &start.fix);
        ClosingRoute {
            distance,
            start,
            turnpoints: points[1..].to_vec(),
            distance_to_start,
            bearing_to_start: azimuth.rem_euclid(360.),
        }
    }

    fn speed_route(&self, turnpoints: speed::Turnpoints) -> Option<Route> {
        let search = self.search(&self.speed, turnpoints.route())?;
        Some(self.route(search.longest(turnpoints)))
    }

    fn triangle(&self) -> Option<Triangle> {
        let search = self.search(&self.closed, RouteSet::TRIANGLE)?;
        let (distance, indices) = search.triangle()?;
        let [start, a, b, c, finish] = indices.map(|index| self.point(index));
        Some(Triangle {
            distance,
            start,
            turnpoints: [a, b, c],
            finish,
        })
    }

    fn out_and_return(&self) -> Option<OutAndReturn> {
        let search = self.search(&self.closed, RouteSet::OUT_AND_RETURN)?;
        let (distance, indices) = search.out_and_return();
        let [start, turnpoint, finish] = indices.map(|index| self.point(index));
        Some(OutAndReturn {
            distance,
            start,
            turnpoint,
            finish,
        })
    }

    fn straight_line(&self) -> Option<Line> {
        let search = self.search(&self.free, RouteSet::STRAIGHT_LINE)?;
        search.straight_line().map(|line| self.line(line))
    }

    fn olc_distance(&self) -> Option<Line> {
        let search = self.search(&self.free, RouteSet::OLC_DISTANCE)?;
        Some(self.line(search.olc_distance()))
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

    fn route(&self, (distance, indices): (f64, impl Iterator<Item = usize>)) -> Route {
        let mut points: Vec<_> = indices.map(|index| self.point(index)).collect();
        points.dedup_by_key(|point| point.index);
        Route { distance, points }
    }
}

/// Shows the selection and the number of fixes, but not the fixes and the state
/// of the searches, which can have millions of values.
impl fmt::Debug for ContestOptimizer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ContestOptimizer")
            .field("selected", &self.selected)
            .field("fix_count", &self.fixes.len())
            .finish_non_exhaustive()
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

/// The result of [`ContestOptimizer::solve_while()`],
/// [`ContestOptimizer::project_while()`], and
/// [`ContestOptimizer::project_closing_while()`].
#[derive(Clone, Debug, PartialEq)]
pub enum Solution<R = Routes> {
    /// The best routes for all fixes so far.
    Final(R),
    /// The best known routes.
    ///
    /// They obey all rules, but better routes can exist. The out-and-return can
    /// have a finish that does not give the shortest leg back.
    Interim(R),
}

/// The best routes of a flight.
///
/// [`ContestOptimizer`] describes the rules for each one. A route is `None` if
/// the caller did not [select](Self::selected()) it. The fields describe the
/// other reasons.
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
/// A score is `None` if the caller did not select all routes that it needs.
/// [`RouteSet`] has a constant with these routes for each score.
///
/// For a flight with several sections without engine use, compare the points of
/// the sections for each score.
///
/// ```
/// use aeroscore::{AreaBonus, ContestOptimizer, Fix, RouteSet};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut optimizer = ContestOptimizer::new(RouteSet::WEGLIDE);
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
    selected: RouteSet,
    /// The best route with at most 5 turnpoints between the start and the
    /// finish, as in WeGlide Free and OLC Classic.
    ///
    /// `None` if the flight has no fixes.
    pub free_5_turnpoints: Option<Route>,
    /// The best route with at most 3 turnpoints between the start and the
    /// finish, as in the DMSt.
    ///
    /// `None` if the flight has no fixes.
    pub free_3_turnpoints: Option<Route>,
    /// The largest FAI triangle.
    ///
    /// `None` if the flight has no valid triangle. A triangle with a perimeter
    /// below 1 m can also be missing.
    pub triangle: Option<Triangle>,
    /// The best out-and-return.
    ///
    /// `None` if the flight has no fixes.
    pub out_and_return: Option<OutAndReturn>,
    /// The longest line between any two fixes that obeys the 1000 m rule.
    ///
    /// `None` if no line between two different fixes obeys this rule, or if an
    /// [interim](Solution::Interim) result does not have a line yet.
    pub straight_line: Option<Line>,
    /// The longest line from the first fix to any fix, as in the OLC Distance.
    ///
    /// The 1000 m rule does not apply to it.
    ///
    /// `None` if the flight has no fixes.
    pub olc_distance: Option<Line>,
    /// The best speed route with at most 2 turnpoints between the start and the
    /// finish, as in WeGlide Speed and in the DMSt speed score.
    ///
    /// `None` if the flight has no fixes.
    pub speed_2_turnpoints: Option<Route>,
    /// The best speed route with at most 3 turnpoints between the start and the
    /// finish, as in Speed-OLC.
    ///
    /// `None` if the flight has no fixes.
    pub speed_3_turnpoints: Option<Route>,
}

impl Routes {
    /// Returns the routes that the optimizer looked for.
    ///
    /// All other routes are `None`.
    pub fn selected(&self) -> RouteSet {
        self.selected
    }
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
        assert_err, assert_ge, assert_le, assert_lt, assert_matches, assert_none, assert_ok,
        assert_some,
    };

    fn indices(route: &Route) -> Vec<usize> {
        route.points().iter().map(|point| point.index).collect()
    }

    /// Returns the indices of the start and the finish.
    fn ends(line: &Line) -> [usize; 2] {
        [line.start(), line.finish()].map(|point| point.index)
    }

    /// Returns all sets of routes.
    fn selections() -> Vec<RouteSet> {
        RouteSet::NAMES
            .iter()
            .fold(vec![RouteSet::EMPTY], |sets, &(route, _)| {
                let larger: Vec<_> = sets.iter().map(|&set| set | route).collect();
                [sets, larger].concat()
            })
    }

    /// Adds the fixes in three parts, with a calculation after each one.
    fn solve(selected: RouteSet, fixes: &[Fix]) -> Routes {
        let mut optimizer = ContestOptimizer::new(selected);
        for part in fixes.chunks(fixes.len().div_ceil(3)) {
            for &fix in part {
                optimizer.push(fix).unwrap();
            }
            optimizer.solve();
        }
        optimizer.solve()
    }

    /// Checks that a result has only the selected routes, and that they are as
    /// good as the ones of an optimizer for all routes.
    #[track_caller]
    fn assert_selected(routes: &Routes, all: &Routes, name: &str) {
        fn distances(routes: &Routes) -> [Option<f64>; 8] {
            [
                routes.free_5_turnpoints.as_ref().map(Route::distance),
                routes.free_3_turnpoints.as_ref().map(Route::distance),
                routes.triangle.as_ref().map(Triangle::distance),
                routes.out_and_return.as_ref().map(OutAndReturn::distance),
                routes.straight_line.as_ref().map(Line::distance),
                routes.olc_distance.as_ref().map(Line::distance),
                routes.speed_2_turnpoints.as_ref().map(Route::distance),
                routes.speed_3_turnpoints.as_ref().map(Route::distance),
            ]
        }
        let large_tolerance =
            RouteSet::TRIANGLE | RouteSet::SPEED_2_TURNPOINTS | RouteSet::SPEED_3_TURNPOINTS;
        let selected = routes.selected();
        let distances = distances(routes).into_iter().zip(distances(all));
        for ((route, _), (actual, expected)) in RouteSet::NAMES.into_iter().zip(distances) {
            let expected = expected.filter(|_| selected.contains(route));
            let context = format!("{name}: {route:?} of {selected:?}");
            assert_eq!(actual.is_some(), expected.is_some(), "{context}");
            let difference = actual.unwrap_or(0.) - expected.unwrap_or(0.);
            let tolerance = if large_tolerance.contains(route) {
                1.
            } else {
                0.005
            };
            assert_le!(difference.abs(), tolerance, "{context}");
        }
    }

    #[test]
    fn debug() {
        let mut optimizer = ContestOptimizer::new(RouteSet::TRIANGLE);
        optimizer.push(fix(50., 6., 200)).unwrap();
        optimizer.push(fix(51., 6., 200)).unwrap();
        assert_eq!(
            format!("{optimizer:?}"),
            "ContestOptimizer { selected: RouteSet(TRIANGLE), fix_count: 2, .. }"
        );
    }

    #[test]
    fn no_fixes() {
        let routes = ContestOptimizer::all().solve();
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
        let mut optimizer = ContestOptimizer::all();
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
        let mut optimizer = ContestOptimizer::all();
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
        let mut optimizer = ContestOptimizer::all();
        for _ in 0..3 {
            optimizer.push(fix(50., 6., 200)).unwrap();
        }
        let routes = optimizer.solve();
        let line = assert_some!(routes.straight_line);
        assert_eq!(line.distance(), 0.);
        assert_eq!(ends(&line), [0, 1]);
        assert_eq!(assert_some!(routes.olc_distance).distance(), 0.);
    }

    /// The 1000 m rule applies only to the straight line.
    #[test]
    fn lines_with_large_altitude_losses() {
        let fixes = [
            fix(0., 179., 500),
            fix(0., 178., i32::MAX),
            fix(0., -179., i32::MIN),
            fix(0., 179.5, 500),
        ];
        let mut optimizer = ContestOptimizer::all();
        for fix in fixes {
            optimizer.push(fix).unwrap();
        }
        let routes = optimizer.solve();

        let lines = [
            (routes.straight_line, [2, 3], 166_979.236),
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
    fn no_straight_line_without_a_valid_finish() {
        let mut optimizer = ContestOptimizer::all();
        optimizer.push(fix(50., 6., 2001)).unwrap();
        optimizer.push(fix(50., 7., 1000)).unwrap();
        assert_none!(optimizer.solve().straight_line);

        // This fix is at the same place as the one before it.
        optimizer.push(fix(50., 7., 1000)).unwrap();
        let line = assert_some!(optimizer.solve().straight_line);
        assert_eq!(line.distance(), 0.);
        assert_eq!(ends(&line), [1, 2]);

        optimizer.push(fix(50., 7., 1001)).unwrap();
        let line = assert_some!(optimizer.solve().straight_line);
        assert_eq!(ends(&line), [0, 3]);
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
        let mut optimizer = ContestOptimizer::all();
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
        let mut optimizer = ContestOptimizer::all();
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
    fn selected_routes() {
        for seed in 0..5 {
            for (name, fixes) in traces::scenarios(seed, 40) {
                let all = solve(RouteSet::ALL, &fixes);
                for selected in selections() {
                    let routes = solve(selected, &fixes);
                    assert_eq!(routes.selected(), selected);
                    assert_selected(&routes, &all, &name);
                }
            }
        }
    }

    /// Returns the number of steps for a calculation after each fix.
    fn steps(selected: RouteSet, fixes: &[Fix]) -> usize {
        let mut optimizer = ContestOptimizer::new(selected);
        let mut steps = 0;
        for &fix in fixes {
            optimizer.push(fix).unwrap();
            optimizer.solve_while(|| {
                steps += 1;
                true
            });
        }
        steps
    }

    #[test]
    fn no_steps_for_other_free_distance_routes() {
        let fixes = near_ties::zigzag(500, 125);
        let [five, three, line, olc_distance, both] = [
            RouteSet::FREE_5_TURNPOINTS,
            RouteSet::FREE_3_TURNPOINTS,
            RouteSet::STRAIGHT_LINE,
            RouteSet::OLC_DISTANCE,
            RouteSet::FREE_5_TURNPOINTS | RouteSet::FREE_3_TURNPOINTS,
        ]
        .map(|selected| steps(selected, &fixes));
        assert_lt!(five, both);
        assert_lt!(three, both);
        assert_lt!(line, three);
        assert_lt!(olc_distance, line);
    }

    #[test]
    fn no_steps_for_other_closed_routes() {
        let fixes = traces::scenarios(0, 200).swap_remove(0).1;
        let [triangle, out_and_return, both] = [
            RouteSet::TRIANGLE,
            RouteSet::OUT_AND_RETURN,
            RouteSet::TRIANGLE | RouteSet::OUT_AND_RETURN,
        ]
        .map(|selected| steps(selected, &fixes));
        assert_lt!(triangle, both);
        assert_lt!(out_and_return, both);
    }

    #[test]
    fn no_steps_for_other_speed_routes() {
        let fixes = traces::scenarios(0, 200).swap_remove(0).1;
        let [two, three, both] = [
            RouteSet::SPEED_2_TURNPOINTS,
            RouteSet::SPEED_3_TURNPOINTS,
            RouteSet::SPEED_2_TURNPOINTS | RouteSet::SPEED_3_TURNPOINTS,
        ]
        .map(|selected| steps(selected, &fixes));
        assert_lt!(two, both);
        assert_lt!(three, both);
    }

    /// The free distance is slow on this flight. It must not delay the speed
    /// routes, and they must not delay the free distance.
    #[test]
    fn searches_take_turns() {
        let mut optimizer = ContestOptimizer::all();
        for fix in near_ties::zigzag(2_000, 1_500) {
            optimizer.push(fix).unwrap();
        }
        let is_final = |optimizer: &ContestOptimizer| {
            let free = optimizer.free.as_ref().map(FreeDistance::is_final);
            [free, optimizer.speed.as_ref().map(SpeedRoutes::is_final)]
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
        let mut optimizer = ContestOptimizer::all();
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
        let mut optimizer = ContestOptimizer::all();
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
            assert_le!(start.fix.altitude(), finish.fix.altitude() + 1000);
            assert!(indices(route).is_sorted_by(|a, b| a < b));
            route.distance()
        })
    }

    /// Interrupts the calculation after a random number of steps, adds fixes,
    /// and compares each result with the brute-force solver.
    fn check_interim_routes(rng: &mut Rng, name: &str, fixes: &[Fix]) {
        let oracle = Oracle::new(fixes);
        let mut optimizer = ContestOptimizer::all();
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
