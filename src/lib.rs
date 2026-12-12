//! Algorithms for glider pilots.
//!
//! [`ContestOptimizer`] finds the best free distance routes, the largest FAI
//! triangle, and the best out-and-return of a flight for online contests.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod closed;
mod fix;
mod free;
mod geodesic;
mod optimizer;
mod rules;
#[cfg(test)]
mod testing;

pub use fix::{Fix, InvalidCoordinates};
pub use optimizer::{
    ContestOptimizer, OutAndReturn, Route, RoutePoint, Routes, Solution, Triangle,
};

#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
