pub mod local_flights;
pub mod near_ties;
pub mod oracle;
pub mod traces;

use crate::Fix;

/// Returns a fix at the time 0.
#[track_caller]
pub fn fix(latitude: f64, longitude: f64, altitude: i32) -> Fix {
    Fix::new(0, latitude, longitude, altitude).unwrap()
}

/// Returns the same longitude in the range from -180 to 180 degrees.
pub fn wrap_longitude(longitude: f64) -> f64 {
    (longitude + 180.).rem_euclid(360.) - 180.
}

/// A SplitMix64 random number generator.
///
/// A seed gives the same random numbers on all platforms. The generated flights
/// can have different rounding errors, because they also use functions such as
/// [`f64::sin()`].
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    /// Returns a uniform value between 0 and 1, without 1.
    pub fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn range(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.unit()
    }

    /// Returns a uniform index below `n`.
    pub fn index(&mut self, n: usize) -> usize {
        (self.unit() * n as f64) as usize
    }

    /// Returns a fix from a uniform distribution over the globe.
    ///
    /// Its altitude is 0.
    pub fn fix(&mut self) -> Fix {
        let latitude = self.range(-1., 1.).asin().to_degrees();
        fix(latitude, self.range(-180., 180.), 0)
    }
}
