//! Algorithms for glider pilots.
//!
//! [`ContestOptimizer`] finds the best free distance routes of a flight for
//! online contests.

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

#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
