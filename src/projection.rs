use crate::{Fix, InvalidCoordinates};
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
/// loss of altitude. It knows nothing about terrain, airspace, or weather.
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

#[cfg(test)]
mod tests;
