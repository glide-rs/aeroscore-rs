//! The predicted way home of a glider.

use crate::geodesic::Ellipsoid;
use crate::{FinalGlide, Fix};

/// The straight way from the last fix of a flight to the home of a
/// [`FinalGlide`].
///
/// The glider keeps its altitude for the *level distance*. Then it descends with
/// a constant glide ratio. Thus the altitude never increases on the way.
///
/// The distance from a fixed place to a point that moves along the way is
/// convex, if the place is less than approximately 6,000 km away. Its maximum
/// over a part of the way is then at one of the two ends of this part.
#[derive(Clone, Copy)]
pub struct GlidePath {
    start: Fix,
    /// The direction at the start in degrees, clockwise from north.
    azimuth: f64,
    /// The length of the complete way in meters.
    length: f64,
    level_distance: f64,
    glide_ratio: f64,
    /// The altitude at home in meters, rounded down.
    final_altitude: i32,
}

/// A point of a [`GlidePath`] that can be the finish of a route.
#[derive(Clone, Copy, Debug)]
pub struct Finish {
    /// The position and the altitude, with the time of the last recorded fix.
    pub fix: Fix,
    /// The distance from the start of the way in meters.
    pub distance: f64,
}

impl GlidePath {
    pub fn new(ellipsoid: &Ellipsoid, start: Fix, glide: FinalGlide) -> Self {
        let (length, azimuth) = ellipsoid.distance_and_azimuth(&start, &glide.home());
        let glide_ratio = glide.glide_ratio();
        let arrival_altitude = glide.arrival_altitude();

        let height = f64::from(start.altitude()) - f64::from(arrival_altitude);
        let level_distance = (length - height.max(0.) * glide_ratio).max(0.);
        let final_altitude = if level_distance > 0. {
            arrival_altitude.min(start.altitude())
        } else {
            let altitude = f64::from(start.altitude()) - length / glide_ratio;
            // A rounding error must not give an altitude below the arrival
            // altitude.
            (altitude.floor() as i32).max(arrival_altitude.min(start.altitude()))
        };
        Self {
            start,
            azimuth,
            length,
            level_distance,
            glide_ratio,
            final_altitude,
        }
    }

    /// Returns the distance in meters that the glider must fly without a loss of
    /// altitude before it can glide home.
    pub fn level_distance(&self) -> f64 {
        self.level_distance
    }

    /// Returns the length of the complete way in meters.
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Returns the altitude at home in meters.
    ///
    /// It is lower than the arrival altitude if the glider is already below the
    /// arrival altitude, because the way does not include a climb.
    pub fn final_altitude(&self) -> i32 {
        self.final_altitude
    }

    /// Returns the distance in meters to the last point that is not below an
    /// altitude.
    ///
    /// Returns `None` if the complete way is below it.
    pub fn distance_above(&self, altitude: i32) -> Option<f64> {
        if altitude > self.start.altitude() {
            None
        } else if altitude <= self.final_altitude {
            Some(self.length)
        } else {
            let loss = f64::from(self.start.altitude()) - f64::from(altitude);
            let distance = self.level_distance + loss * self.glide_ratio;
            Some(distance.min(self.length))
        }
    }

    /// Returns the last point that is not below an altitude.
    ///
    /// Returns `None` if the complete way is below it.
    pub fn last_point_above(&self, ellipsoid: &Ellipsoid, altitude: i32) -> Option<Finish> {
        let distance = self.distance_above(altitude)?;
        let altitude = altitude.max(self.final_altitude);
        let fix = ellipsoid.destination(&self.start, self.azimuth, distance, altitude);
        Some(Finish { fix, distance })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::fix;
    use claims::{assert_le, assert_none, assert_some};

    /// Returns a way of 111.319 km to the west along the equator.
    fn path(altitude: i32, arrival_altitude: i32, glide_ratio: f64) -> GlidePath {
        let glide = FinalGlide::new(0., 7., arrival_altitude, glide_ratio).unwrap();
        GlidePath::new(&Ellipsoid::wgs84(), fix(0., 8., altitude), glide)
    }

    #[track_caller]
    fn assert_point(path: &GlidePath, altitude: i32, expected: (f64, f64, i32)) {
        let (distance, longitude, expected_altitude) = expected;
        let point = assert_some!(path.last_point_above(&Ellipsoid::wgs84(), altitude));
        assert_le!((point.distance - distance).abs(), 0.001);
        assert_le!((point.fix.longitude() - longitude).abs(), 1e-8);
        assert_le!(point.fix.latitude().abs(), 1e-8);
        assert_eq!(point.fix.altitude(), expected_altitude);
    }

    #[test]
    fn level_part_before_the_descent() {
        let path = path(1500, 500, 40.);
        assert_le!((path.level_distance() - 71_319.491).abs(), 0.001);
        assert_eq!(path.final_altitude(), 500);

        assert_none!(path.last_point_above(&Ellipsoid::wgs84(), 1501));
        let longitude = |distance: f64| 8. - distance / 111_319.490_793;
        assert_point(&path, 1500, (71_319.491, longitude(71_319.491), 1500));
        assert_point(&path, 1499, (71_359.491, longitude(71_359.491), 1499));
        assert_point(&path, 501, (111_279.491, longitude(111_279.491), 501));
        assert_point(&path, 500, (111_319.491, 7., 500));
        assert_point(&path, -200, (111_319.491, 7., 500));
    }

    #[test]
    fn arrival_above_the_arrival_altitude() {
        // The descent of 2782.99 m ends between two whole altitudes.
        let path = path(2500, -800, 40.);
        assert_eq!(path.level_distance(), 0.);
        assert_eq!(path.final_altitude(), -283);
        assert_point(&path, 2500, (0., 8., 2500));
        assert_point(&path, -283, (111_319.491, 7., -283));
    }

    #[test]
    fn no_climb_to_the_arrival_altitude() {
        let path = path(300, 500, 40.);
        assert_eq!(path.level_distance(), path.length());
        assert_eq!(path.final_altitude(), 300);
        assert_none!(path.last_point_above(&Ellipsoid::wgs84(), 301));
        assert_point(&path, 300, (111_319.491, 7., 300));
    }

    #[test]
    fn already_at_home() {
        let glide = FinalGlide::new(0., 8., 500, 40.).unwrap();
        let path = GlidePath::new(&Ellipsoid::wgs84(), fix(0., 8., 700), glide);
        assert_eq!(path.level_distance(), 0.);
        assert_eq!(path.final_altitude(), 700);
        assert_point(&path, 600, (0., 8., 700));
    }
}
