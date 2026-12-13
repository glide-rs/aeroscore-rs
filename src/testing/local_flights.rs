//! Generated flights that stay in one place, with one fix for each second.
//!
//! The coordinates have the resolution of an IGC file. Many fixes are thus at
//! exactly the same place.
//!
//! The benchmarks include this file, so it can use only the public API.

use crate::Fix;

/// Returns a fix from its time in seconds and its offsets in meters to the east
/// and to the north.
fn fix(time: usize, east: f64, north: f64) -> Fix {
    /// The number of IGC coordinate units in one degree.
    const RESOLUTION: f64 = 60_000.;

    let [latitude, longitude] = [50. + north / 111_230., 8. + east / 71_696.]
        .map(|degrees| (degrees * RESOLUTION).round() / RESOLUTION);
    Fix::new(time as i32, latitude, longitude, 500).unwrap()
}

/// Waits on the ground with a GPS noise of at most 2 m in each direction.
pub fn wait(n: usize) -> Vec<Fix> {
    let mut state = 17_u64;
    let mut noise = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        4. * (state >> 32) as f64 / f64::from(u32::MAX) - 2.
    };
    (0..n).map(|i| fix(i, noise(), noise())).collect()
}

/// Repeats a circle with the given radius in meters at a speed of 30 m/s.
pub fn laps(n: usize, radius: f64) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let (sin, cos) = (30. * i as f64 / radius).sin_cos();
            fix(i, radius * cos, radius * sin)
        })
        .collect()
}
