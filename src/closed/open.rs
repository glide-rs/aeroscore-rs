//! The search for the routes that the glider can still complete.
//!
//! An *open* route has a start and turnpoints, but no finish. The glider can
//! complete it if it flies back to the start, so the closing distance and the
//! 1000 m rule exclude no open route. The search is thus the one for a new
//! [`Window`] with all fixes. Only a route with a fix that the previous search
//! did not use is new. All others are settled.
//!
//! An open route is a result only if it is better than the best closed one.
//!
//! # Interruptions
//!
//! The search uses the tree of the closed routes, but it cannot change it. New
//! fixes can get into the tree while this search is not complete. The search for
//! the closed routes does not have this case, because its new fixes wait. The
//! new fixes cannot hide an open route:
//!
//! - A node never loses a fix. A new leaf becomes a part of a node, or it gets a
//!   new branch above the node. Each candidate, and its parts together, thus
//!   still contain all routes from before.
//! - The bound of a waiting candidate does not include the new fixes, so it can
//!   exclude a route with one of them. The next search finds this route, because
//!   only the fixes from the start of the previous search are settled.
//! - The bounds from the [center](super::tree::Tree#center) are correct for each
//!   center, so it can move.

use super::triangle::{MIN_REMOTE_PERIMETER, SEARCH_TOLERANCE};
use super::{Candidate, ClosedRoutes, Stage, Window};
use crate::RouteSet;

impl ClosedRoutes {
    /// Returns `true` if the projection is complete for all fixes.
    pub fn is_projected(&self) -> bool {
        self.is_final() && self.open.is_idle() && self.open_fixes == self.tree.len()
    }

    /// Does one small part of the projection.
    ///
    /// The projection must not be [complete](Self::is_projected).
    pub fn step_projection(&mut self) {
        if !self.is_final() {
            self.step();
        } else if !self.open.examine_next(&self.tree) {
            self.search_open_routes();
        }
    }

    /// Starts the search for the open routes with a fix after the previous
    /// search.
    fn search_open_routes(&mut self) {
        let window = Window {
            start: 0,
            finish: self.tree.len() - 1,
        };
        // A window with one fix has no routes, so it is always settled.
        let settled = Window {
            start: 0,
            finish: self.open_fixes.saturating_sub(1),
        };
        self.open_fixes = self.tree.len();

        let open = &mut self.open;
        open.stage = Stage::SearchOpenRoutes { window, settled };
        open.use_radius = open.perimeter < MIN_REMOTE_PERIMETER;
        if open.selected.contains(RouteSet::OUT_AND_RETURN) {
            let root = self.tree.root();
            open.pairs.push(Candidate::unbounded([root; 2]));
        }
        open.add_triples(&self.tree, window, settled);
    }

    /// Returns the perimeter in meters of the largest known open triangle, and
    /// the indices of the start and the turnpoints.
    ///
    /// The start is the one that is nearest to the last fix. Returns `None` if
    /// the triangle is not larger than the closed one.
    pub fn open_triangle(&self) -> Option<(f64, [usize; 4])> {
        let [_, a, b, c, _] = self.open.triangle?;
        // After the glider completes this triangle, the search for the closed
        // routes can miss it by this tolerance.
        if self.open.perimeter <= self.search.perimeter + SEARCH_TOLERANCE {
            return None;
        }
        let last = self.tree.fixes().last()?;
        let start = self.tree.nearest_start(last, a);
        let indices = [start, a, b, c].map(|fix| fix as usize);
        Some((self.open.perimeter, indices))
    }

    /// Returns the distance in meters of the longest known open out-and-return,
    /// and the indices of the start and the turnpoint.
    ///
    /// Returns `None` if the outbound leg is not longer than the closed one.
    pub fn open_out_and_return(&self) -> Option<(f64, [usize; 2])> {
        let route = &self.open.out_and_return;
        if route.outbound <= self.search.out_and_return.outbound {
            return None;
        }
        let [start, turnpoint, _] = route.fixes;
        // Another fix at the same place can have a lower altitude.
        let place = &self.tree.fixes()[start as usize];
        let start = self.tree.nearest_start(place, turnpoint);
        let indices = [start, turnpoint].map(|fix| fix as usize);
        Some((route.distance(), indices))
    }
}
