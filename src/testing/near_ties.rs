//! Generated flights with many routes of almost the same length.
//!
//! Such flights can need much more time than recorded flights of the same
//! length.

use crate::Fix;

/// Glides with a wave in the track and in the altitude.
pub fn wave(n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let x = i as f64;
            let altitude = 3800. - x / 3. + 800. * (x / 233.).cos();
            let latitude = 47. + 0.004 * (x / 201.).sin();
            Fix::new(latitude, 8. + 0.000_4 * x, altitude as i32).unwrap()
        })
        .collect()
}

/// Glides and changes between two sides of a straight line with each fix.
pub fn zigzag(n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let latitude = 48. + 0.000_1 * (i % 2) as f64;
            Fix::new(latitude, 8. + 0.000_4 * i as f64, 2700 - (i / 4) as i32).unwrap()
        })
        .collect()
}
