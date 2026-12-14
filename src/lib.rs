//! Algorithms for glider pilots.
//!
//! [`ContestOptimizer`] finds the best free distance routes, the largest FAI
//! triangle, the best out-and-return, the longest straight lines, and the best
//! speed routes of a flight for online contests. A [`RouteSet`] selects some of
//! them. [`Routes`] combines them into the scores of these contests.
//!
//! [`ContestOptimizer::project()`] returns the best free distance routes if the
//! glider now flies home. [`ContestOptimizer::project_closing()`] returns the
//! closed routes that the glider can still complete.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod closed;
mod closing;
mod fix;
mod free;
mod geodesic;
mod glide_path;
mod optimizer;
mod path;
mod projection;
mod route_set;
mod rules;
mod scores;
mod span;
mod speed;
#[cfg(test)]
mod testing;

pub use closing::{ClosingRoute, ClosingRoutes};
pub use fix::{Fix, InvalidCoordinates};
pub use optimizer::{
    ContestOptimizer, FixOutOfOrder, Line, OutAndReturn, Route, RoutePoint, Routes, Solution,
    Triangle,
};
pub use projection::{
    FinalGlide, GlidePoint, InvalidFinalGlide, ProjectedPoint, ProjectedRoute, ProjectedRoutes,
};
pub use route_set::RouteSet;
pub use scores::{AreaBonus, DmstFreeRoute, DmstFreeScore, OlcPlusScore, SpeedScore, WeGlideScore};

#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
