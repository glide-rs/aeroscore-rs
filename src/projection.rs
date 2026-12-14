use crate::{Fix, InvalidCoordinates, RoutePoint};
use thiserror::Error;

/// A plan for the way home: a straight line from the last fix to the home
/// airfield, or to any other place.
///
/// The glider keeps its current altitude until it reaches the *glide slope*.
/// This is the line with the given glide ratio that ends at home at the arrival
/// altitude. Then the glider follows the slope. If the glider is already above
/// the slope, it glides at once and arrives higher. If it is below the arrival
/// altitude, it stays at its current altitude. The plan never includes a climb.
///
/// The plan assumes that the glider finds enough lift for the part without a
/// loss of altitude. [`ProjectedRoutes::level_distance()`] returns the length of
/// this part. The optimizer knows nothing about terrain, airspace, or weather.
///
/// [`ProjectedRoutes::level_distance()`]: crate::ProjectedRoutes::level_distance
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FinalGlide {
    /// The place and the arrival altitude. The time has no meaning.
    home: Fix,
    glide_ratio: f64,
}

impl FinalGlide {
    /// Creates a plan from the WGS84 coordinates of the home in degrees, the
    /// arrival altitude in whole meters, and the glide ratio.
    ///
    /// The arrival altitude must come from the same source as the altitudes of
    /// the fixes. For fixes with pressure altitudes, it is the pressure altitude
    /// that the logger will record there, and not the elevation of the airfield
    /// above sea level. It can include a safety margin.
    ///
    /// The glide ratio is the distance over the ground divided by the loss of
    /// altitude. It includes the effect of the wind on the way home. For
    /// example, the value is 40 if the glider loses 25 m for each kilometer.
    ///
    /// # Errors
    ///
    /// Returns [`InvalidFinalGlide::Coordinates`] for the same coordinates as
    /// [`Fix::new()`], and [`InvalidFinalGlide::GlideRatio`] if the glide ratio
    /// is not a finite number above 0.
    pub fn new(
        latitude: f64,
        longitude: f64,
        arrival_altitude: i32,
        glide_ratio: f64,
    ) -> Result<Self, InvalidFinalGlide> {
        let home = Fix::new(0, latitude, longitude, arrival_altitude)?;
        if !glide_ratio.is_finite() || glide_ratio <= 0. {
            return Err(InvalidFinalGlide::GlideRatio(glide_ratio));
        }
        Ok(Self { home, glide_ratio })
    }

    /// Returns the WGS84 latitude of the home in degrees, positive in the north.
    pub fn latitude(&self) -> f64 {
        self.home.latitude()
    }

    /// Returns the WGS84 longitude of the home in degrees, positive in the east.
    pub fn longitude(&self) -> f64 {
        self.home.longitude()
    }

    /// Returns the arrival altitude in meters.
    pub fn arrival_altitude(&self) -> i32 {
        self.home.altitude()
    }

    /// Returns the distance over the ground divided by the loss of altitude.
    pub fn glide_ratio(&self) -> f64 {
        self.glide_ratio
    }

    pub(crate) fn home(&self) -> Fix {
        self.home
    }
}

/// The error of [`FinalGlide::new()`].
#[derive(Clone, Copy, Debug, PartialEq, Error)]
#[non_exhaustive]
pub enum InvalidFinalGlide {
    /// The latitude or the longitude of the home is outside its valid range.
    #[error(transparent)]
    Coordinates(#[from] InvalidCoordinates),
    /// The glide ratio is not a finite number above 0.
    #[error("invalid glide ratio: {0}")]
    GlideRatio(f64),
}

/// The best routes if the glider now flies home as in a [`FinalGlide`].
///
/// [`ContestOptimizer::project()`] describes how the optimizer finds them. All
/// routes belong to the same way home. Routes from different plans must not be
/// combined into one score, because the glider can follow only one of them.
///
/// [`ContestOptimizer::project()`]: crate::ContestOptimizer::project
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct ProjectedRoutes {
    pub(crate) glide: FinalGlide,
    pub(crate) level_distance: f64,
    /// The best route with at most 5 turnpoints between the start and the
    /// finish.
    ///
    /// `None` if the flight has no fixes, or if the caller did not select
    /// [`RouteSet::FREE_5_TURNPOINTS`](crate::RouteSet::FREE_5_TURNPOINTS).
    pub free_5_turnpoints: Option<ProjectedRoute>,
    /// The best route with at most 3 turnpoints between the start and the
    /// finish.
    ///
    /// `None` if the flight has no fixes, or if the caller did not select
    /// [`RouteSet::FREE_3_TURNPOINTS`](crate::RouteSet::FREE_3_TURNPOINTS).
    pub free_3_turnpoints: Option<ProjectedRoute>,
}

impl ProjectedRoutes {
    /// Returns the plan for the way home.
    pub fn glide(&self) -> FinalGlide {
        self.glide
    }

    /// Returns the distance in meters that the glider must fly without a loss of
    /// altitude before it can glide home.
    ///
    /// The result is 0 if the glider can glide home now, and if the flight has
    /// no fixes. It is the complete distance to the home if the glider is below
    /// the arrival altitude.
    pub fn level_distance(&self) -> f64 {
        self.level_distance
    }
}

/// A free distance route that obeys the
/// [rules](crate::ContestOptimizer#rules), with a finish that can be on the way
/// home.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedRoute {
    pub(crate) distance: f64,
    pub(crate) points: Vec<ProjectedPoint>,
}

impl ProjectedRoute {
    /// Returns the sum of the distances between consecutive points in meters.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Returns the start, the turnpoints, and the finish in time order.
    ///
    /// Only the finish can be a [`ProjectedPoint::Glide`]. If it is also a
    /// recorded fix, the way home does not give a longer route.
    pub fn points(&self) -> &[ProjectedPoint] {
        &self.points
    }
}

/// A start, turnpoint, or finish of a [`ProjectedRoute`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProjectedPoint {
    /// A recorded fix.
    Recorded(RoutePoint),
    /// A point of the predicted way home.
    Glide(GlidePoint),
}

/// A point of the way home of a [`FinalGlide`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GlidePoint {
    latitude: f64,
    longitude: f64,
    altitude: i32,
}

impl GlidePoint {
    /// Returns the WGS84 latitude in degrees, positive in the north.
    pub fn latitude(&self) -> f64 {
        self.latitude
    }

    /// Returns the WGS84 longitude in degrees, positive in the east.
    pub fn longitude(&self) -> f64 {
        self.longitude
    }

    /// Returns the predicted altitude in meters, rounded down.
    ///
    /// It has the same source as the altitudes of the fixes.
    pub fn altitude(&self) -> i32 {
        self.altitude
    }
}

impl From<Fix> for GlidePoint {
    fn from(fix: Fix) -> Self {
        Self {
            latitude: fix.latitude(),
            longitude: fix.longitude(),
            altitude: fix.altitude(),
        }
    }
}

#[cfg(test)]
mod tests;
