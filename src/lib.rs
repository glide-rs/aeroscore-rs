//! Algorithms for glider pilots.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod fix;
mod free;
mod geodesic;
mod optimizer;
mod rules;
#[cfg(test)]
mod testing;

pub use fix::{Fix, InvalidCoordinates};
pub use optimizer::{ContestOptimizer, Route, RoutePoint, Routes, Solution};
