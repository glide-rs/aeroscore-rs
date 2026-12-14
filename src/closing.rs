use crate::RoutePoint;
use crate::rules::min_finish_altitude;

/// The closed routes that the glider can still complete if it now flies back to
/// their start.
///
/// [`ContestOptimizer::project_closing()`] describes how the optimizer finds
/// them. The two routes can have different starts, so the glider can often
/// complete only one of them.
///
/// [`ContestOptimizer::project_closing()`]: crate::ContestOptimizer::project_closing
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct ClosingRoutes {
    /// The largest FAI triangle.
    ///
    /// `None` if it is not more than 0.9 m larger than
    /// [`Routes::triangle`](crate::Routes::triangle), or if the caller did not
    /// select [`RouteSet::TRIANGLE`](crate::RouteSet::TRIANGLE).
    pub triangle: Option<ClosingRoute>,
    /// The out-and-return with the longest leg from the start to the turnpoint.
    ///
    /// `None` if this leg is not longer than the one of
    /// [`Routes::out_and_return`](crate::Routes::out_and_return), or if the
    /// caller did not select
    /// [`RouteSet::OUT_AND_RETURN`](crate::RouteSet::OUT_AND_RETURN).
    pub out_and_return: Option<ClosingRoute>,
}

/// A route that is complete when the glider is back at the start.
///
/// All turnpoints are recorded fixes. The route needs a finish that obeys the
/// [rules](crate::ContestOptimizer#closed-routes): at most 1,000 m away from the
/// [start](Self::start), and not below the
/// [minimum altitude](Self::min_finish_altitude).
#[derive(Clone, Debug, PartialEq)]
pub struct ClosingRoute {
    pub(crate) distance: f64,
    pub(crate) start: RoutePoint,
    pub(crate) turnpoints: Vec<RoutePoint>,
    pub(crate) distance_to_start: f64,
    pub(crate) bearing_to_start: f64,
}

impl ClosingRoute {
    /// Returns the distance of the complete route in meters.
    ///
    /// For a triangle, this is the perimeter. For an out-and-return, it is two
    /// times the length of the leg from the start to the turnpoint. The
    /// distance of the out-and-return can become up to 2 km longer if the
    /// finish is farther away from the turnpoint than the start.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Returns the start, which is the place to fly to.
    pub fn start(&self) -> RoutePoint {
        self.start
    }

    /// Returns the turnpoints in time order.
    ///
    /// A triangle has three, and an out-and-return has one. The first one can be
    /// the same fix as the start, and the last one can be the last fix of the
    /// flight.
    pub fn turnpoints(&self) -> &[RoutePoint] {
        &self.turnpoints
    }

    /// Returns the distance from the last fix of the flight to the start in
    /// meters.
    ///
    /// It can be below 1,000 m if the glider is near the start, but too low for
    /// a finish.
    pub fn distance_to_start(&self) -> f64 {
        self.distance_to_start
    }

    /// Returns the direction from the last fix of the flight to the start in
    /// degrees, clockwise from true north.
    ///
    /// The value is between 0 and 360. The shortest way is a geodesic, so the
    /// direction can change along the way. The value has no meaning if the
    /// [distance](Self::distance_to_start) is 0.
    pub fn bearing_to_start(&self) -> f64 {
        self.bearing_to_start
    }

    /// Returns the lowest altitude in meters that the 1000 m rule permits for
    /// the finish.
    ///
    /// This is the altitude of the start minus 1000 m. It has the same source as
    /// the altitudes of the fixes, for example the pressure altitude. It
    /// contains no safety margin, and it can be below the ground.
    pub fn min_finish_altitude(&self) -> i32 {
        min_finish_altitude(self.start.fix.altitude())
    }
}

#[cfg(test)]
mod tests;
