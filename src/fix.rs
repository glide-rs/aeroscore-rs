use std::error::Error;
use std::fmt;

/// One recorded position of a flight.
///
/// The coordinates are always valid, because [`Fix::new()`] rejects all other
/// values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fix {
    latitude: f64,
    longitude: f64,
    altitude: i32,
}

impl Fix {
    /// Creates a fix from WGS84 coordinates in degrees and an altitude in whole
    /// meters.
    ///
    /// North and east are positive. The altitude has no effect on distances.
    /// Only the [1000 m rule] uses it. All fixes of a flight must use the same
    /// altitude source, for example the pressure altitude.
    ///
    /// [1000 m rule]: crate::ContestOptimizer#rules
    ///
    /// # Errors
    ///
    /// Returns [`InvalidCoordinates`] if the latitude is not between -90 and 90
    /// degrees, if the longitude is not between -180 and 180 degrees, or if one
    /// of them is NaN. The limits are valid values.
    pub fn new(latitude: f64, longitude: f64, altitude: i32) -> Result<Self, InvalidCoordinates> {
        if !(-90. ..=90.).contains(&latitude) || !(-180. ..=180.).contains(&longitude) {
            return Err(InvalidCoordinates {
                latitude,
                longitude,
            });
        }

        Ok(Self {
            latitude,
            longitude,
            altitude,
        })
    }

    /// Returns the WGS84 latitude in degrees, positive in the north.
    pub fn latitude(&self) -> f64 {
        self.latitude
    }

    /// Returns the WGS84 longitude in degrees, positive in the east.
    pub fn longitude(&self) -> f64 {
        self.longitude
    }

    /// Returns the altitude in meters.
    pub fn altitude(&self) -> i32 {
        self.altitude
    }
}

/// The error of [`Fix::new()`] for a latitude or longitude outside its valid
/// range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InvalidCoordinates {
    latitude: f64,
    longitude: f64,
}

impl fmt::Display for InvalidCoordinates {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            latitude,
            longitude,
        } = self;
        write!(
            f,
            "invalid coordinates: latitude {latitude}, longitude {longitude}"
        )
    }
}

impl Error for InvalidCoordinates {}

#[cfg(test)]
mod tests {
    use super::*;
    use claims::{assert_err, assert_ok};

    #[test]
    fn valid_coordinates() {
        let fix = assert_ok!(Fix::new(50.8, -6.2, 1200));
        assert_eq!(fix.latitude(), 50.8);
        assert_eq!(fix.longitude(), -6.2);
        assert_eq!(fix.altitude(), 1200);

        assert_ok!(Fix::new(90., 180., 0));
        assert_ok!(Fix::new(-90., -180., 0));
    }

    #[test]
    fn invalid_coordinates() {
        for (latitude, longitude) in [
            (90.001, 0.),
            (-90.001, 0.),
            (0., 180.001),
            (0., -180.001),
            (f64::NAN, 0.),
            (0., f64::NAN),
            (f64::INFINITY, 0.),
        ] {
            assert_err!(Fix::new(latitude, longitude, 0));
        }

        let error = assert_err!(Fix::new(91.5, 6., 0));
        assert_eq!(
            error.to_string(),
            "invalid coordinates: latitude 91.5, longitude 6"
        );
    }
}
