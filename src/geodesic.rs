//! Distances on the WGS84 ellipsoid, and an upper bound for them.

use crate::Fix;
#[cfg(test)]
use geographiclib_rs::DirectGeodesic;
use geographiclib_rs::{GeodesicLine, InverseGeodesic, capability};

/// The equatorial radius of the ellipsoid in meters.
const EQUATORIAL_RADIUS: f64 = 6_378_137.;
const FLATTENING: f64 = 1. / 298.257_223_563;
const ECCENTRICITY_SQUARED: f64 = FLATTENING * (2. - FLATTENING);

/// The smallest radius of curvature of the ellipsoid in meters.
///
/// This is the radius of the meridian at the equator.
const MIN_CURVATURE_RADIUS: f64 = EQUATORIAL_RADIUS * (1. - ECCENTRICITY_SQUARED);

/// The WGS84 ellipsoid with the precomputed constants of `geographiclib`.
pub struct Ellipsoid(geographiclib_rs::Geodesic);

impl Ellipsoid {
    pub fn wgs84() -> Self {
        Self(geographiclib_rs::Geodesic::wgs84())
    }

    /// Returns the length of the geodesic between two fixes in meters.
    ///
    /// The geodesic is the shortest line on the surface of the ellipsoid. The
    /// altitudes have no effect.
    pub fn distance(&self, a: &Fix, b: &Fix) -> f64 {
        self.0
            .inverse(a.latitude(), a.longitude(), b.latitude(), b.longitude())
    }

    /// Returns the length of the geodesic between two fixes in meters, and its
    /// azimuth at `a` in degrees.
    ///
    /// The azimuth is the direction to `b`, clockwise from north.
    pub fn distance_and_azimuth(&self, a: &Fix, b: &Fix) -> (f64, f64) {
        let (distance, azimuth, _, _): (f64, f64, f64, f64) =
            self.0
                .inverse(a.latitude(), a.longitude(), b.latitude(), b.longitude());
        (distance, azimuth)
    }

    /// Prepares the geodesic for several distances along the same line.
    pub fn line(&self, start: &Fix, azimuth: f64) -> Line {
        let mask = capability::LATITUDE | capability::LONGITUDE | capability::DISTANCE_IN;
        Line(GeodesicLine::new(
            &self.0,
            start.latitude(),
            start.longitude(),
            azimuth,
            Some(mask),
            None,
            None,
        ))
    }

    #[cfg(test)]
    /// Returns the end of the geodesic with the given start, azimuth in degrees,
    /// and length in meters.
    ///
    /// The result has the time of the start and the given altitude.
    pub fn destination(&self, start: &Fix, azimuth: f64, distance: f64, altitude: i32) -> Fix {
        let (latitude, longitude) =
            self.0
                .direct(start.latitude(), start.longitude(), azimuth, distance);
        Fix::new(start.time(), latitude, longitude, altitude)
            .expect("a geodesic has valid coordinates")
    }
}

/// A geodesic with a fixed start and azimuth.
#[derive(Clone, Copy)]
pub struct Line(GeodesicLine);

impl Line {
    pub fn coordinates(&self, distance: f64) -> (f64, f64) {
        let mask = capability::LATITUDE | capability::LONGITUDE;
        let (_, latitude, longitude, ..) = self.0._gen_position(false, distance, mask);
        (latitude, longitude)
    }
}

/// A position relative to the center of the earth in meters.
///
/// The position of a fix is on the surface of the ellipsoid. Interpolated
/// positions are below the surface.
#[derive(Clone, Copy, Debug)]
pub struct Position([f64; 3]);

impl From<&Fix> for Position {
    fn from(fix: &Fix) -> Self {
        let (sin_latitude, cos_latitude) = fix.latitude().to_radians().sin_cos();
        let (sin_longitude, cos_longitude) = fix.longitude().to_radians().sin_cos();
        let radius =
            EQUATORIAL_RADIUS / (1. - ECCENTRICITY_SQUARED * sin_latitude * sin_latitude).sqrt();

        Self([
            radius * cos_latitude * cos_longitude,
            radius * cos_latitude * sin_longitude,
            radius * (1. - ECCENTRICITY_SQUARED) * sin_latitude,
        ])
    }
}

impl Position {
    /// Returns the length of the chord to `other` in meters.
    ///
    /// The chord is the straight line through the earth.
    #[inline]
    pub fn chord(self, other: Self) -> f64 {
        let [x, y, z] = [0, 1, 2].map(|i| self.0[i] - other.0[i]);
        (x * x + y * y + z * z).sqrt()
    }

    /// Returns the coordinate along an axis through the center of the earth.
    ///
    /// `axis` is the unit vector of its direction.
    pub fn along(self, axis: [f64; 3]) -> f64 {
        self.0[0] * axis[0] + self.0[1] * axis[1] + self.0[2] * axis[2]
    }

    /// Returns the position at the fraction `t` of the chord to `other`.
    #[inline]
    pub fn interpolate(self, other: Self, t: f64) -> Self {
        Self([0, 1, 2].map(|i| self.0[i] + (other.0[i] - self.0[i]) * t))
    }

    /// Returns [`max_distance()`] for the chord between two positions.
    #[inline]
    pub fn max_distance(self, other: Self) -> f64 {
        max_distance(self.chord(other))
    }
}

/// An upper limit for the slope of [`max_distance()`] for chords up to
/// 4,000 km.
pub const NEAR_SLOPE: f64 = 1.1;

/// The largest chord in meters from the first fix of a flight for
/// [`NEAR_SLOPE`].
///
/// The chord between two such fixes is at most 4,000 km.
pub const NEAR_LIMIT: f64 = 2_000_000.;

/// An upper limit for the slope of [`max_distance()`] for all chords.
///
/// The linear part of the bound has this slope.
pub const FAR_SLOPE: f64 = 1.87;

/// A point on the linear part of [`max_distance()`]: the chord and the value,
/// both in meters.
///
/// The chord is slightly below `x = 0.1`, where the proof for the polynomial
/// ends. The value is already larger than the polynomial there.
const FAR_START: [f64; 2] = [4_006_880., 4_076_870.];

/// The length in meters that covers the rounding errors of the positions and of
/// the polynomial in [`max_distance()`].
const BOUND_PADDING: f64 = 0.000_002;

/// Returns an upper bound in meters for the length of a geodesic with the given
/// chord.
///
/// This *distance bound* is the maximum of a polynomial and a line. The
/// polynomial decides for short chords, and the line for long ones. The bound
/// is increasing and convex in the chord. The pruning of the optimizer depends
/// on both properties and on the limits [`NEAR_SLOPE`] and [`FAR_SLOPE`].
///
/// # Chords up to 4,007 km
///
/// Let R be [`MIN_CURVATURE_RADIUS`]. A geodesic is a space curve with a
/// curvature of at most 1/R. Schur's comparison theorem compares it with a
/// circle of radius R: if its length s is at most πR, then its chord c is at
/// least `2R sin(s / 2R)`. Thus s is at most the *arc* `2R asin(c / 2R)`. The
/// next section shows that a geodesic longer than πR has a chord of at least
/// 12,570 km, so the arc bounds all geodesics with the chords of this section.
///
/// With `x = (c / 2R)²`, `factor` has the first four terms of the Taylor series
/// of the arc divided by c. The coefficient 0.034 covers the rest of the series
/// for `x <= 0.1`: its coefficients decrease from 35/1152, so the rest is at
/// most `35/1152 x⁴ / (1 - x)`. The slope stays below 1.055 in this range.
///
/// # Longer chords
///
/// The line goes through [`FAR_START`] with the slope [`FAR_SLOPE`]. At
/// `x = 0.1` it is above the polynomial and thus above the arc. At a chord of
/// 12,570 km it is above 20,089 km.
///
/// - If s is at most πR (19,903 km), the arc bounds it. The arc is convex and
///   below the line at both ends of the range from 4,007 km to 12,570 km, so it
///   is below the line in the whole range. For longer chords, the line is above
///   πR.
/// - If s is longer, its first part of length πR has a chord of at least 2R
///   (12,671 km). No geodesic is longer than 20,004 km, so the remaining part
///   shortens the chord by at most 101 km. Thus the chord is at least
///   12,570 km, and the line is above 20,004 km.
///
/// The polynomial is below the line at `x = 0.1` and at the longest possible
/// chord. It is convex, so it is below the line between them. Thus the slope of
/// the bound is [`FAR_SLOPE`] there. The bound is convex, because the maximum
/// of two convex functions is convex.
#[inline]
pub fn max_distance(chord: f64) -> f64 {
    const SCALE: f64 = 0.25 / (MIN_CURVATURE_RADIUS * MIN_CURVATURE_RADIUS);

    let x = chord * chord * SCALE;
    let factor = 1. + x * (1. / 6. + x * (3. / 40. + x * (5. / 112. + x * 0.034)));
    let [far_chord, far_distance] = FAR_START;
    (chord * factor + BOUND_PADDING).max(far_distance + FAR_SLOPE * (chord - far_chord))
}

/// The greatest length in meters for which [`max_excess()`] has a bound.
const MAX_EXCESS_LENGTH: f64 = 1_000_000.;

/// Returns an upper bound in meters for the *excess* of [`max_distance()`].
///
/// The excess is the difference between the distance bound and the length of
/// the geodesic. The result is valid for all geodesics that are not longer than
/// `length`. It is infinite if `length` is more than [`MAX_EXCESS_LENGTH`].
///
/// # Proof
///
/// Let s be the length of a geodesic, c its chord, R the smallest radius of
/// curvature of the ellipsoid, and M the largest one.
///
/// The curvature vector of a geodesic is perpendicular to the surface, and its
/// length is at least 1/M. The perpendicular direction turns by at most s/R
/// along the geodesic. Thus the unit tangents at two points differ by at least
/// `u cos(s/R) / M`, where u is the length of the geodesic between these
/// points. The scalar product of two unit vectors is 1 minus half the square of
/// their difference. The integral of this product over all pairs of points is
/// c², so
///
/// ```text
/// c² <= s² - s⁴ cos²(s/R) / 12 M²
/// c  <= s  - s³ cos²(s/R) / 24 M²
/// ```
///
/// The polynomial starts with `c + c³ / 24 R²`. The chord is at most s, so the
/// excess is at most
///
/// ```text
/// s³ / 24 (1 / R² - cos²(s/R) / M²) + the other terms for c = s
/// ```
///
/// Divided by s³, this increases with s. At s = 1,000 km, it is less than
/// `1 / 510 R²`, with the M of 6,399,594 m at the poles.
pub fn max_excess(length: f64) -> f64 {
    const SCALE: f64 = 1. / (510. * MIN_CURVATURE_RADIUS * MIN_CURVATURE_RADIUS);

    if length <= MAX_EXCESS_LENGTH {
        // The rounding errors can add to the padding instead of using it.
        length * length * length * SCALE + 2. * BOUND_PADDING
    } else {
        f64::INFINITY
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{Rng, fix, wrap_longitude};
    use claims::{assert_ge, assert_le};

    /// The longest possible chord in meters.
    ///
    /// It is the diameter of the equator.
    const LONGEST_CHORD: f64 = 2. * EQUATORIAL_RADIUS;

    #[test]
    fn distance_of_one_degree_of_latitude() {
        let distance = Ellipsoid::wgs84().distance(&fix(0., 0., 0), &fix(1., 0., 500));
        assert_le!((distance - 110_574.389).abs(), 0.001);
    }

    #[test]
    fn distance_across_the_antimeridian() {
        let ellipsoid = Ellipsoid::wgs84();
        let distance = ellipsoid.distance(&fix(0., 179.5, 0), &fix(0., -179.5, 0));
        let expected = ellipsoid.distance(&fix(0., 0., 0), &fix(0., 1., 0));
        assert_le!((distance - expected).abs(), 1e-6);
    }

    #[test]
    fn destination_is_the_end_of_the_geodesic() {
        let ellipsoid = Ellipsoid::wgs84();
        let mut rng = Rng::new(44);
        for _ in 0..1_000 {
            let [a, b] = [rng.fix(), rng.fix()];
            let (distance, azimuth) = ellipsoid.distance_and_azimuth(&a, &b);
            assert_le!((distance - ellipsoid.distance(&a, &b)).abs(), 1e-6);

            let end = ellipsoid.destination(&a, azimuth, distance, 700);
            assert_le!(ellipsoid.distance(&end, &b), 1e-6, "{a:?} {b:?}");
            assert_eq!(end.altitude(), 700);
            let line = ellipsoid.line(&a, azimuth);
            for length in [0., distance * 0.5, distance] {
                let direct = ellipsoid.destination(&a, azimuth, length, 700);
                assert_eq!(
                    line.coordinates(length),
                    (direct.latitude(), direct.longitude())
                );
            }
        }
    }

    #[track_caller]
    fn assert_bounded(ellipsoid: &Ellipsoid, a: Fix, b: Fix) -> [f64; 2] {
        let distance = ellipsoid.distance(&a, &b);
        let bound = Position::from(&a).max_distance((&b).into());
        assert_le!(distance, bound, "{a:?} {b:?}");
        [distance, bound]
    }

    #[test]
    fn max_distance_is_close_for_short_distances() {
        let ellipsoid = Ellipsoid::wgs84();
        let mut rng = Rng::new(41);
        for _ in 0..100_000 {
            let a = rng.fix();
            let offset = 10f64.powf(rng.range(-6., 1.));
            let b = fix(
                (a.latitude() + rng.range(-offset, offset)).clamp(-90., 90.),
                (a.longitude() + rng.range(-offset, offset)).clamp(-180., 180.),
                0,
            );
            let [distance, bound] = assert_bounded(&ellipsoid, a, b);
            // The bound uses the smallest radius of curvature R. The largest
            // one is 1 % larger, so the bound is too large by at most
            // approximately `distance³ / 1,200 R²`.
            let limit = 0.000_01 + distance.powi(3) / MIN_CURVATURE_RADIUS.powi(2) / 1_100.;
            assert_le!(bound - distance, limit, "{a:?} {b:?}");
        }
    }

    #[test]
    fn max_excess_covers_the_difference_to_the_distance() {
        let ellipsoid = Ellipsoid::wgs84();
        let mut rng = Rng::new(43);
        for _ in 0..100_000 {
            let a = rng.fix();
            let offset = 10f64.powf(rng.range(-6., 1.2));
            let b = fix(
                (a.latitude() + rng.range(-offset, offset)).clamp(-90., 90.),
                wrap_longitude(a.longitude() + rng.range(-offset, offset)),
                0,
            );
            let [distance, bound] = assert_bounded(&ellipsoid, a, b);
            assert_le!(bound - distance, max_excess(distance), "{a:?} {b:?}");
            assert_le!(max_excess(distance), max_excess(distance * 1.1));
        }
        assert_le!(max_excess(100_000.), 0.05);
        assert_eq!(max_excess(1_000_001.), f64::INFINITY);
    }

    #[test]
    fn max_distance_covers_the_whole_globe() {
        let ellipsoid = Ellipsoid::wgs84();
        let mut rng = Rng::new(42);
        for _ in 0..100_000 {
            let a = rng.fix();
            assert_bounded(&ellipsoid, a, rng.fix());

            // The other side of the globe has the longest geodesics.
            let offset = 10f64.powf(rng.range(-6., 1.));
            let antipode = fix(
                (-a.latitude() + rng.range(-offset, offset)).clamp(-90., 90.),
                wrap_longitude(a.longitude() + 180. + rng.range(-offset, offset)),
                0,
            );
            assert_bounded(&ellipsoid, a, antipode);
        }
        assert_bounded(&ellipsoid, fix(90., 0., 0), fix(-90., 0., 0));
        assert_bounded(&ellipsoid, fix(0., 0., 0), fix(0., 180., 0));
    }

    #[test]
    fn max_distance_is_increasing_and_convex() {
        const STEP: f64 = 100.;
        let mut previous = max_distance(0.);
        let mut previous_slope = 1.;
        for i in 1..=(LONGEST_CHORD / STEP) as usize {
            let chord = i as f64 * STEP;
            let bound = max_distance(chord);
            let slope = (bound - previous) / STEP;
            assert_ge!(slope, previous_slope - 1e-9, "{chord}");
            let limit = if chord <= 4_000_000. {
                NEAR_SLOPE
            } else {
                FAR_SLOPE + 1e-9
            };
            assert_le!(slope, limit, "{chord}");
            previous = bound;
            previous_slope = slope;
        }
    }
}
