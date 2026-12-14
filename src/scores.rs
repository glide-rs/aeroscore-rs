use crate::{Line, OutAndReturn, Route, RouteSet, Routes, Triangle};

impl Routes {
    /// Returns the WeGlide Free score.
    ///
    /// `None` if the flight has no fixes, or if the selection does not contain
    /// [`RouteSet::WEGLIDE`].
    pub fn weglide(&self) -> Option<WeGlideScore> {
        if !self.selected().contains(RouteSet::WEGLIDE) {
            return None;
        }
        let free_distance = self.free_5_turnpoints.clone()?;
        let out_and_return = self.out_and_return.clone().map(AreaBonus::OutAndReturn);
        let triangle = self.triangle.clone().map(AreaBonus::Triangle);
        let area_bonus = [out_and_return, triangle]
            .into_iter()
            .flatten()
            .max_by(|a, b| a.points().total_cmp(&b.points()))?;
        Some(WeGlideScore {
            points: kilometers(free_distance.distance()) + area_bonus.points(),
            free_distance,
            area_bonus,
        })
    }

    /// Returns the DMSt score for a flight without a declared task.
    ///
    /// `None` if the flight has no fixes, or if the selection does not contain
    /// [`RouteSet::DMST_FREE`].
    pub fn dmst_free(&self) -> Option<DmstFreeScore> {
        if !self.selected().contains(RouteSet::DMST_FREE) {
            return None;
        }
        let straight_line = self.straight_line.clone();
        let out_and_return = self.out_and_return.clone();
        let triangle = self.triangle.clone();
        let free_distance = self.free_3_turnpoints.clone();
        [
            straight_line.map(DmstFreeRoute::StraightLine),
            out_and_return.map(DmstFreeRoute::OutAndReturn),
            triangle.map(DmstFreeRoute::Triangle),
            free_distance.map(DmstFreeRoute::FreeDistance),
        ]
        .into_iter()
        .flatten()
        .map(|route| DmstFreeScore {
            points: route.points(),
            route,
        })
        .max_by(|a, b| a.points.total_cmp(&b.points))
    }

    /// Returns the OLC Plus score.
    ///
    /// `None` if the flight has no fixes, or if the selection does not contain
    /// [`RouteSet::OLC_PLUS`].
    pub fn olc_plus(&self) -> Option<OlcPlusScore> {
        if !self.selected().contains(RouteSet::OLC_PLUS) {
            return None;
        }
        let classic = self.free_5_turnpoints.clone()?;
        let triangle = self.triangle.clone();
        let olc_distance = self.olc_distance.clone()?;
        let triangle_distance = triangle.as_ref().map_or(0., Triangle::distance);
        let bonus_distance = triangle_distance + olc_distance.distance();
        Some(OlcPlusScore {
            points: kilometers(classic.distance()) + 0.3 * kilometers(bonus_distance),
            classic,
            triangle,
            olc_distance,
        })
    }

    /// Returns the [WeGlide Speed] score.
    ///
    /// `None` only if [`Self::speed_2_turnpoints`] is `None`.
    ///
    /// [WeGlide Speed]: https://docs.weglide.org/contests/international/sprint.html
    pub fn weglide_speed(&self) -> Option<SpeedScore> {
        self.speed_2_turnpoints.clone().map(SpeedScore::new)
    }

    /// Returns the [DMSt] speed score.
    ///
    /// The raw points are the same as for [`Self::weglide_speed()`]. The
    /// contests can use different handicaps.
    ///
    /// `None` only if [`Self::speed_2_turnpoints`] is `None`.
    ///
    /// [DMSt]: https://docs.weglide.org/contests/national/dmst.html
    pub fn dmst_speed(&self) -> Option<SpeedScore> {
        self.speed_2_turnpoints.clone().map(SpeedScore::new)
    }

    /// Returns the [Speed-OLC] score.
    ///
    /// The score for the [OLC League] can be lower. Its rules take the turnpoints
    /// from the OLC Classic route, and the average speed must be at least
    /// 20 km/h.
    ///
    /// `None` only if [`Self::speed_3_turnpoints`] is `None`.
    ///
    /// [Speed-OLC]: https://www.onlinecontest.org/olc-3.0/segelflugszene/cms.html?url=rules_overview%2Fb3_en
    /// [OLC League]: https://www.onlinecontest.org/olc-3.0/segelflugszene/cms.html?url=rules_overview%2Fb5_en
    pub fn speed_olc(&self) -> Option<SpeedScore> {
        self.speed_3_turnpoints.clone().map(SpeedScore::new)
    }
}

fn kilometers(meters: f64) -> f64 {
    meters / 1000.
}

/// The [WeGlide Free] score of a flight.
///
/// The points are the sum of:
///
/// - 1 point for each kilometer of the free distance with at most 5 turnpoints
/// - the [`AreaBonus`]
///
/// [`Routes::weglide()`] calculates it.
///
/// [WeGlide Free]: https://docs.weglide.org/contests/international/free.html
#[derive(Clone, Debug, PartialEq)]
pub struct WeGlideScore {
    points: f64,
    free_distance: Route,
    area_bonus: AreaBonus,
}

impl WeGlideScore {
    /// Returns the [raw points](Routes#scores).
    pub fn points(&self) -> f64 {
        self.points
    }

    /// Returns the free distance route with at most 5 turnpoints.
    pub fn free_distance(&self) -> &Route {
        &self.free_distance
    }

    /// Returns the route that gives the area bonus.
    pub fn area_bonus(&self) -> &AreaBonus {
        &self.area_bonus
    }
}

/// The route that gives the area bonus of a [`WeGlideScore`].
///
/// Only the route with more points counts.
#[derive(Clone, Debug, PartialEq)]
pub enum AreaBonus {
    /// The largest FAI triangle, with 0.3 points for each kilometer.
    Triangle(Triangle),
    /// The best out-and-return, with 0.2 points for each kilometer.
    OutAndReturn(OutAndReturn),
}

impl AreaBonus {
    fn points(&self) -> f64 {
        match self {
            Self::Triangle(triangle) => 0.3 * kilometers(triangle.distance()),
            Self::OutAndReturn(route) => 0.2 * kilometers(route.distance()),
        }
    }
}

/// The [DMSt] distance score of a flight without a declared task.
///
/// Only the [`DmstFreeRoute`] with the most points counts.
/// [`Routes::dmst_free()`] selects it.
///
/// [DMSt]: https://docs.weglide.org/contests/national/dmst.html
#[derive(Clone, Debug, PartialEq)]
pub struct DmstFreeScore {
    points: f64,
    route: DmstFreeRoute,
}

impl DmstFreeScore {
    /// Returns the [raw points](Routes#scores).
    pub fn points(&self) -> f64 {
        self.points
    }

    /// Returns the route that gives the points.
    pub fn route(&self) -> &DmstFreeRoute {
        &self.route
    }
}

/// The route of a [`DmstFreeScore`].
#[derive(Clone, Debug, PartialEq)]
pub enum DmstFreeRoute {
    /// The free distance with at most 3 turnpoints, with 1 point for each
    /// kilometer.
    FreeDistance(Route),
    /// The largest FAI triangle, with 1.4 points for each kilometer.
    Triangle(Triangle),
    /// The best out-and-return, with 1.3 points for each kilometer.
    OutAndReturn(OutAndReturn),
    /// The longest line between any two fixes that obeys the 1000 m rule, with
    /// 1.3 points for each kilometer.
    ///
    /// WeGlide did not apply this rule to the line because of a bug, and it does
    /// not correct the results of older flights. These results can thus have
    /// more points.
    StraightLine(Line),
}

impl DmstFreeRoute {
    fn points(&self) -> f64 {
        match self {
            Self::FreeDistance(route) => kilometers(route.distance()),
            Self::Triangle(triangle) => 1.4 * kilometers(triangle.distance()),
            Self::OutAndReturn(route) => 1.3 * kilometers(route.distance()),
            Self::StraightLine(line) => 1.3 * kilometers(line.distance()),
        }
    }
}

/// The [OLC Plus] score of a flight.
///
/// The points are the sum of:
///
/// - 1 point for each kilometer of the OLC Classic distance
/// - 0.3 points for each kilometer of the largest FAI triangle
/// - 0.3 points for each kilometer of the OLC Distance
///
/// [`Routes::olc_plus()`] calculates it.
///
/// [OLC Plus]: https://www.onlinecontest.org/olc-3.0/segelflugszene/cms.html?url=rules_overview%2Fb2_en
#[derive(Clone, Debug, PartialEq)]
pub struct OlcPlusScore {
    points: f64,
    classic: Route,
    triangle: Option<Triangle>,
    olc_distance: Line,
}

impl OlcPlusScore {
    /// Returns the [raw points](Routes#scores).
    pub fn points(&self) -> f64 {
        self.points
    }

    /// Returns the OLC Classic route, which is the free distance route with at
    /// most 5 turnpoints.
    pub fn classic(&self) -> &Route {
        &self.classic
    }

    /// Returns the largest FAI triangle, or `None` if the flight has no valid
    /// triangle.
    pub fn triangle(&self) -> Option<&Triangle> {
        self.triangle.as_ref()
    }

    /// Returns the longest line from the first fix.
    ///
    /// The 1000 m rule does not apply to it.
    pub fn olc_distance(&self) -> &Line {
        &self.olc_distance
    }
}

/// The speed score of a flight.
///
/// The points are the distance of the route in kilometers, divided by 2 hours.
/// The contests always use 2 hours, also if the route needs less time.
///
/// [`Routes::weglide_speed()`], [`Routes::dmst_speed()`], and
/// [`Routes::speed_olc()`] calculate it.
#[derive(Clone, Debug, PartialEq)]
pub struct SpeedScore {
    points: f64,
    route: Route,
}

impl SpeedScore {
    fn new(route: Route) -> Self {
        let points = kilometers(route.distance()) / 2.;
        Self { points, route }
    }

    /// Returns the [raw points](Routes#scores).
    pub fn points(&self) -> f64 {
        self.points
    }

    /// Returns the speed route.
    pub fn route(&self) -> &Route {
        &self.route
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::fix;
    use crate::{ContestOptimizer, Fix};
    use claims::{assert_le, assert_matches, assert_none, assert_some};

    /// The length of one degree on the equator in kilometers.
    const DEGREE: f64 = 111.319_491;

    fn solve(fixes: &[Fix]) -> Routes {
        let mut optimizer = ContestOptimizer::all();
        for &fix in fixes {
            optimizer.push(fix).unwrap();
        }
        optimizer.solve()
    }

    #[track_caller]
    fn assert_points(actual: f64, expected: f64) {
        assert_le!((actual - expected).abs(), 0.005, "{actual} != {expected}");
    }

    #[test]
    fn no_fixes() {
        let routes = solve(&[]);
        assert_none!(routes.weglide());
        assert_none!(routes.dmst_free());
        assert_none!(routes.olc_plus());
        assert_none!(routes.weglide_speed());
        assert_none!(routes.dmst_speed());
        assert_none!(routes.speed_olc());
    }

    /// Each missing route could make the points too low.
    #[test]
    fn missing_routes() {
        use RouteSet as Set;

        let corners = [(0., 0.), (0., 1.), (0.87, 0.5), (0., 0.)];
        let fixes = corners.map(|(lat, lon)| fix(lat, lon, 500));
        let scores = |selected| {
            let mut optimizer = ContestOptimizer::new(selected);
            for fix in fixes {
                optimizer.push(fix).unwrap();
            }
            let routes = optimizer.solve();
            [
                routes.weglide().map(|score| score.points()),
                routes.dmst_free().map(|score| score.points()),
                routes.olc_plus().map(|score| score.points()),
                routes.weglide_speed().map(|score| score.points()),
                routes.dmst_speed().map(|score| score.points()),
                routes.speed_olc().map(|score| score.points()),
            ]
        };
        let all = scores(Set::ALL);

        let contests = [
            (
                Set::WEGLIDE,
                &[Set::FREE_5_TURNPOINTS, Set::TRIANGLE, Set::OUT_AND_RETURN][..],
            ),
            (
                Set::DMST_FREE,
                &[
                    Set::FREE_3_TURNPOINTS,
                    Set::TRIANGLE,
                    Set::OUT_AND_RETURN,
                    Set::STRAIGHT_LINE,
                ],
            ),
            (
                Set::OLC_PLUS,
                &[Set::FREE_5_TURNPOINTS, Set::TRIANGLE, Set::OLC_DISTANCE],
            ),
            (Set::WEGLIDE_SPEED, &[Set::SPEED_2_TURNPOINTS]),
            (Set::DMST_SPEED, &[Set::SPEED_2_TURNPOINTS]),
            (Set::SPEED_OLC, &[Set::SPEED_3_TURNPOINTS]),
        ];
        for (i, (contest, routes)) in contests.into_iter().enumerate() {
            assert_points(assert_some!(scores(contest)[i]), assert_some!(all[i]));
            for missing in routes {
                let others = Set::NAMES
                    .into_iter()
                    .filter(|(route, _)| route != missing)
                    .fold(Set::EMPTY, |set, (route, _)| set | route);
                assert_none!(scores(others)[i], "{contest:?} without {missing:?}");
            }
        }
    }

    #[test]
    fn one_fix() {
        let routes = solve(&[fix(0., 0., 500)]);
        assert_eq!(assert_some!(routes.weglide()).points(), 0.);
        assert_eq!(assert_some!(routes.dmst_free()).points(), 0.);
        assert_eq!(assert_some!(routes.olc_plus()).points(), 0.);
        assert_eq!(assert_some!(routes.speed_olc()).points(), 0.);
    }

    /// The divisor is 2 hours, but the route needs only 4 seconds.
    #[test]
    fn speed() {
        let longitudes = [0., 1., 0., 1., 0.].into_iter().enumerate();
        let fixes: Vec<_> = longitudes
            .map(|(i, longitude)| Fix::new(i as i32, 0., longitude, 500).unwrap())
            .collect();
        let routes = solve(&fixes);

        for score in [routes.weglide_speed(), routes.dmst_speed()] {
            let score = assert_some!(score);
            assert_points(score.points(), 1.5 * DEGREE);
            assert_eq!(score.route().points().len(), 4);
        }
        let score = assert_some!(routes.speed_olc());
        assert_points(score.points(), 2. * DEGREE);
        assert_eq!(Some(score.route()), routes.speed_3_turnpoints.as_ref());
    }

    #[test]
    fn triangle() {
        let corners = [(0., 0.), (0., 1.), (0.87, 0.5), (0., 0.)];
        let routes = solve(&corners.map(|(lat, lon)| fix(lat, lon, 500)));
        // The free distance is the same as the perimeter.
        let perimeter = assert_some!(&routes.triangle).distance() / 1000.;

        let score = assert_some!(routes.weglide());
        assert_points(score.points(), 1.3 * perimeter);
        assert_matches!(score.area_bonus(), AreaBonus::Triangle(_));

        let score = assert_some!(routes.dmst_free());
        assert_points(score.points(), 1.4 * perimeter);
        assert_matches!(score.route(), DmstFreeRoute::Triangle(_));

        let score = assert_some!(routes.olc_plus());
        assert_points(score.points(), 1.3 * perimeter + 0.3 * DEGREE);
        assert_some!(score.triangle());
    }

    #[test]
    fn out_and_return() {
        let routes = solve(&[0., 1., 0.].map(|lon| fix(0., lon, 500)));

        let score = assert_some!(routes.weglide());
        assert_points(score.points(), 2.4 * DEGREE);
        assert_matches!(score.area_bonus(), AreaBonus::OutAndReturn(_));

        let score = assert_some!(routes.dmst_free());
        assert_points(score.points(), 2.6 * DEGREE);
        assert_matches!(score.route(), DmstFreeRoute::OutAndReturn(_));

        let score = assert_some!(routes.olc_plus());
        assert_points(score.points(), 2.3 * DEGREE);
        assert_none!(score.triangle());
    }

    /// The area bonus of WeGlide is the one with more points, not the one with
    /// the greater distance.
    #[test]
    fn triangle_shorter_than_the_out_and_return() {
        let corners = [(0., 0.), (0., 1.), (0.87, 0.5), (0., 0.), (0., -1.8)];
        let corners = [&corners[..], &[(0., 0.)]].concat();
        let fixes: Vec<_> = corners
            .iter()
            .map(|&(lat, lon)| fix(lat, lon, 500))
            .collect();
        let routes = solve(&fixes);
        let triangle = assert_some!(&routes.triangle).distance();
        assert_le!(triangle, assert_some!(&routes.out_and_return).distance());

        let score = assert_some!(routes.weglide());
        assert_matches!(score.area_bonus(), AreaBonus::Triangle(_));
    }

    #[test]
    fn free_distance() {
        let routes = solve(&[0., 1., 0.5].map(|lon| fix(0., lon, 500)));

        let score = assert_some!(routes.dmst_free());
        assert_points(score.points(), 1.5 * DEGREE);
        assert_matches!(score.route(), DmstFreeRoute::FreeDistance(_));
    }

    #[test]
    fn straight_line() {
        let routes = solve(&[fix(0., 0., 1999), fix(0., 1., 1000)]);

        let score = assert_some!(routes.dmst_free());
        assert_points(score.points(), 1.3 * DEGREE);
        assert_matches!(score.route(), DmstFreeRoute::StraightLine(_));
    }

    /// The 1000 m rule permits only the OLC Distance.
    #[test]
    fn large_altitude_loss() {
        let routes = solve(&[fix(0., 0., 3000), fix(0., 1., 1000)]);

        assert_eq!(assert_some!(routes.weglide()).points(), 0.);
        assert_eq!(assert_some!(routes.dmst_free()).points(), 0.);
        assert_points(assert_some!(routes.olc_plus()).points(), 0.3 * DEGREE);
    }
}
