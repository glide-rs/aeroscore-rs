//! Algorithms for glider pilots.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod fix;
#[cfg_attr(not(test), expect(dead_code, reason = "no algorithm uses it yet"))]
mod geodesic;
#[cfg_attr(not(test), expect(dead_code, reason = "no algorithm uses it yet"))]
mod rules;
#[cfg(test)]
mod testing;

pub use fix::{Fix, InvalidCoordinates};
