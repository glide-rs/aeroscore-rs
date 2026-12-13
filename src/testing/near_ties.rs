//! Generated flights with many routes of almost the same length, and with one fix
//! for each second.
//!
//! Such flights can need much more time than recorded flights of the same
//! length.
//!
//! The benchmarks include this file, so it can use only the public API.

use crate::Fix;

/// Glides with a wave in the track and in the altitude.
pub fn wave(n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let x = i as f64;
            let altitude = 3800. - x / 3. + 800. * (x / 233.).cos();
            let latitude = 47. + 0.004 * (x / 201.).sin();
            Fix::new(i as i32, latitude, 8. + 0.000_4 * x, altitude as i32).unwrap()
        })
        .collect()
}

/// Glides and changes between two sides of a straight line with each fix.
///
/// The altitude decreases by approximately `descent` meters. The 1000 m rule
/// has an effect only if `descent` is more than 1,000.
pub fn zigzag(n: usize, descent: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let latitude = 48. + 0.000_1 * (i % 2) as f64;
            let altitude = 2700 - descent * i / n;
            let longitude = 8. + 0.000_4 * i as f64;
            Fix::new(i as i32, latitude, longitude, altitude as i32).unwrap()
        })
        .collect()
}
