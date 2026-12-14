//! The largest FAI triangle and the best out-and-return of a growing flight.
//!
//! Both are *closed* routes: the finish is at most [`MAX_CLOSING_DISTANCE`]
//! away from the start. The 1000 m rule also applies to them. A [`Window`] is
//! the part of the flight from a start to a finish that obey both rules.
//!
//! [`MAX_CLOSING_DISTANCE`]: crate::rules::MAX_CLOSING_DISTANCE
//!
//! - A *triangle* has three turnpoints inside a window. Its shape must obey the
//!   rules in the [`triangle`] module. The best one has the greatest
//!   *perimeter*, the sum of the distances between the turnpoints.
//! - An *out-and-return* has one turnpoint. The best one has the longest
//!   *outbound leg* from the start to the turnpoint. Its finish is the one with
//!   the shortest *return leg* from the turnpoint to the finish. The distance
//!   is two times the longer leg.
//!
//! The distance of the out-and-return is thus not the quantity that the search
//! maximizes. A later finish with a shorter return leg can make the distance
//! smaller.
//!
//! # Search
//!
//! The [`Tree`] groups fixes by their place. A *candidate* is a combination of
//! two or three nodes, for all routes that use one fix from each node. A search
//! starts with the root in each position. It drops a candidate if an upper
//! bound shows that no route in it is better than the best known one, or if the
//! time ranges of the nodes exclude all windows. Otherwise, it splits a node
//! and examines the parts, down to single fixes.
//!
//! Nodes at the same place can overlap in time. The time ranges then exclude
//! less, but they never exclude a valid route. At single fixes, all checks are
//! exact.
//!
//! # Stages
//!
//! The first calculation processes all fixes so far together. It finds the
//! latest finish for each start. A route is possible if its last turnpoint is
//! not after the latest finish of a start at or before the first turnpoint. One
//! search then covers all windows.
//!
//! Each later fix is the finish of one new window, from the earliest possible
//! start to this fix. All other new windows are parts of it. Only these routes
//! are new:
//!
//! - Out-and-returns that were not possible with an earlier finish. A longer
//!   outbound leg always belongs to such a route, because the search for the
//!   earlier finish would have found it otherwise.
//! - Triangles that are not inside an older window. The new window usually
//!   overlaps with older ones. All triangles in the longest overlap are
//!   *settled*. The new search needs at least one turnpoint outside of it.
//!
//! The list of windows contains no window that is a part of another one.
//! Their starts and finishes are thus both in increasing order. The windows
//! that start inside the new one, and the last one that starts before it,
//! include the longest overlap: earlier windows also have earlier finishes.
//!
//! New fixes wait until the active searches are complete, so the tree and the
//! windows do not change during a search.
//!
//! The [`open`] module uses the same tree and the same searches for the routes
//! that the glider can still complete.
//!
//! # Accuracy
//!
//! The outbound leg is the longest one, except for rounding errors. The search
//! for a triangle drops triangles that are at most
//! [`SEARCH_TOLERANCE`](triangle::SEARCH_TOLERANCE) larger than the largest
//! known one. This perimeter never decreases, so the result is at most this
//! tolerance below the optimum, also after many updates.
//!
//! If several outbound legs have exactly the same length, the result can be any
//! of them. Each one can have another return leg and thus another distance. The
//! result then depends on the stages that found it.
//!
//! # Cost
//!
//! The memory is proportional to the number of fixes n. The index has fewer
//! than 2n nodes, and the number of candidates in memory has a fixed limit. The
//! time has no useful limit: if no bound excluded anything, one new fix could
//! need time proportional to n³. Recorded flights, long waits, and repeated
//! circles usually need some microseconds.

mod open;
mod out_and_return;
#[cfg(test)]
mod tests;
mod tree;
mod triangle;

use crate::{Fix, RouteSet};
use out_and_return::OutAndReturn;
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use tree::{NodeId, Tree};

/// Finds the largest FAI triangle and the best out-and-return.
pub struct ClosedRoutes {
    tree: Tree,
    /// The number of fixes at the last update of the [center](Tree#center).
    centered_fixes: u32,
    search: Search,
    /// The search for the [open] routes.
    open: Search,
    /// The number of fixes at the start of the last search for the open routes.
    open_fixes: u32,
}

/// The state of the searches in a [`Tree`].
struct Search {
    selected: RouteSet,
    stage: Stage,
    /// The windows that are not a part of another window, in time order.
    ///
    /// Windows with only one fix can be missing.
    windows: Vec<Window>,

    /// The pairs that the search for an out-and-return has to examine, with the
    /// next one at the end.
    pairs: Vec<Candidate<2>>,
    /// An upper bound in meters for the distance between consecutive fixes.
    ///
    /// Used only in the first calculation.
    longest_step: f64,
    out_and_return: OutAndReturn,

    /// The triples that the search for a triangle has to examine, with the next
    /// one at the end.
    triples: Vec<Candidate<3>>,
    /// Further triples, which the search examines when `triples` is empty.
    ///
    /// The triple with the largest bound comes first. This finds a large
    /// triangle early, so that its perimeter excludes many other triples.
    best_triples: BinaryHeap<Candidate<3>>,
    /// The perimeter of the largest known triangle in meters, or 0.
    perimeter: f64,
    /// The start, the turnpoints, and the finish of the largest known triangle.
    triangle: Option<[u32; 5]>,

    /// `true` if the searches use the bounds from the [center](Tree#center).
    ///
    /// They need more time than the other ones, and they help only if the
    /// flight repeats small circles.
    use_radius: bool,
}

/// The part of the calculation that is in progress.
enum Stage {
    /// Adds all fixes of the first calculation to the tree.
    IndexFixes,
    /// Finds the latest finish for each start from `start` on.
    FindFinishes { start: u32 },
    /// Searches the routes of the first calculation in all windows.
    SearchAllWindows,
    /// Searches the routes that a new fix makes possible.
    SearchNewWindow {
        window: Window,
        /// The part of the window without new triangles.
        settled: Window,
    },
    /// Searches the [open] routes that the last fixes make possible.
    SearchOpenRoutes {
        /// All fixes at the start of the search.
        window: Window,
        /// The part of the window without new routes.
        settled: Window,
    },
}

/// The fixes from a possible start to a possible finish.
#[derive(Clone, Copy)]
struct Window {
    start: u32,
    finish: u32,
}

impl Window {
    /// Returns the number of fixes, or 0 if the finish is before the start.
    fn len(self) -> u32 {
        (self.finish + 1).saturating_sub(self.start)
    }
}

/// A group of routes that use one fix from each of `N` nodes.
#[derive(Clone, Copy)]
struct Candidate<const N: usize> {
    nodes: [NodeId; N],
    /// The upper bound in meters for the length that the search maximizes.
    bound: f64,
}

impl<const N: usize> Candidate<N> {
    /// Returns a candidate that the search always examines.
    fn unbounded(nodes: [NodeId; N]) -> Self {
        let bound = f64::INFINITY;
        Self { nodes, bound }
    }
}

/// Compares only the bounds.
impl<const N: usize> Ord for Candidate<N> {
    fn cmp(&self, other: &Self) -> Ordering {
        self.bound.total_cmp(&other.bound)
    }
}

impl<const N: usize> PartialOrd for Candidate<N> {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl<const N: usize> PartialEq for Candidate<N> {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other).is_eq()
    }
}

impl<const N: usize> Eq for Candidate<N> {}

impl ClosedRoutes {
    /// The results for routes that are not in `selected` are not correct.
    pub fn new(selected: RouteSet) -> Self {
        Self {
            tree: Tree::new(),
            centered_fixes: 0,
            search: Search::new(selected),
            open: Search::new(selected),
            open_fixes: 0,
        }
    }

    /// Adds the next fix.
    ///
    /// [`Self::step()`] does the searches.
    pub fn push(&mut self, fix: Fix) {
        self.tree.push(fix);
    }

    /// Returns `true` if the calculation is complete for all fixes.
    pub fn is_final(&self) -> bool {
        let is_idle = match self.search.stage {
            Stage::IndexFixes => self.tree.fixes().is_empty(),
            Stage::FindFinishes { .. } => false,
            _ => self.search.is_idle(),
        };
        is_idle && self.tree.is_complete()
    }

    /// Returns the perimeter in meters of the largest known triangle, and the
    /// indices of its start, turnpoints, and finish.
    ///
    /// Also before the calculation is complete, the triangle obeys all rules.
    pub fn triangle(&self) -> Option<(f64, [usize; 5])> {
        let triangle = self.search.triangle?;
        Some((self.search.perimeter, triangle.map(|fix| fix as usize)))
    }

    /// Returns the distance in meters of the best known out-and-return, and the
    /// indices of its start, turnpoint, and finish.
    ///
    /// Also before the calculation is complete, the route obeys all rules. But
    /// a finish with a shorter return leg can exist. There must be at least one
    /// fix.
    pub fn out_and_return(&self) -> (f64, [usize; 3]) {
        let route = &self.search.out_and_return;
        (route.distance(), route.fixes.map(|fix| fix as usize))
    }

    /// Does one small part of the calculation.
    ///
    /// The calculation must not be [final](Self::is_final).
    pub fn step(&mut self) {
        if self.search.examine_next(&self.tree) {
            return;
        }
        match self.search.stage {
            Stage::IndexFixes if !self.tree.is_complete() => {
                self.tree.index_next_fix();
            }
            Stage::IndexFixes => self.search.stage = Stage::FindFinishes { start: 0 },
            Stage::FindFinishes { start } if start < self.tree.len() => {
                self.find_finish(start);
                self.search.stage = Stage::FindFinishes { start: start + 1 };
            }
            Stage::FindFinishes { .. } => self.search_all_windows(),
            _ => self.add_fix(),
        }
    }

    /// Finds the latest finish for a start of the first calculation.
    fn find_finish(&mut self, start: u32) {
        let finish = self.tree.latest_finish(start);
        self.tree.set_last_finish(start, finish);
        let windows = &mut self.search.windows;
        if windows.last().is_none_or(|last| last.finish < finish) {
            windows.push(Window { start, finish });
        }
        if start > 0 {
            let [previous, fix] = [start - 1, start].map(|fix| self.tree.leaf(fix));
            let [_, step] = previous.distances(fix);
            self.search.longest_step = self.search.longest_step.max(step);
        }
    }

    fn search_all_windows(&mut self) {
        self.search.stage = Stage::SearchAllWindows;
        self.tree.update_branches();

        let longest_window = self.search.windows.iter().max_by_key(|window| window.len());
        if let Some(&window) = longest_window {
            self.move_center(window);
            let root = self.tree.root();
            let search = &mut self.search;
            if search.selected.contains(RouteSet::TRIANGLE) {
                search.best_triples.push(Candidate::unbounded([root; 3]));
            }
            if search.selected.contains(RouteSet::OUT_AND_RETURN) {
                search.pairs.push(Candidate::unbounded([root; 2]));
                // The search examines this pair first. It usually finds a long
                // outbound leg, which then excludes many other pairs.
                let start = NodeId::leaf(window.start);
                search.pairs.push(Candidate::unbounded([start, root]));
            }
        }
    }

    /// Adds one fix after the first calculation, and starts the searches for
    /// the routes that it makes possible.
    fn add_fix(&mut self) {
        let finish = self.tree.index_next_fix();
        let start = self.tree.earliest_start(finish);
        let search = &mut self.search;
        search.update_finish(&self.tree, finish);

        let window = Window { start, finish };
        let settled = if start < finish {
            if search.selected.contains(RouteSet::OUT_AND_RETURN) {
                let root = self.tree.root();
                search.pairs.push(Candidate::unbounded([root; 2]));
            }
            search.add_window(window)
        } else {
            window
        };
        search.stage = Stage::SearchNewWindow { window, settled };
        if window.len() >= 3 {
            self.search_triangles(window, settled);
        }
    }

    /// Moves the center to the middle of a window.
    fn move_center(&mut self, window: Window) {
        self.tree.move_center(window.start, window.finish);
        self.centered_fixes = self.tree.len();
    }
}

impl Search {
    fn new(selected: RouteSet) -> Self {
        Self {
            selected,
            stage: Stage::IndexFixes,
            windows: Vec::new(),
            pairs: Vec::new(),
            longest_step: 0.,
            out_and_return: OutAndReturn::default(),
            triples: Vec::new(),
            best_triples: BinaryHeap::new(),
            perimeter: 0.,
            triangle: None,
            use_radius: true,
        }
    }

    /// Returns `true` if there is nothing left to examine.
    fn is_idle(&self) -> bool {
        self.pairs.is_empty() && self.triples.is_empty() && self.best_triples.is_empty()
    }

    /// Examines the next candidate.
    ///
    /// Returns `false` if the search is [idle](Self::is_idle).
    fn examine_next(&mut self, tree: &Tree) -> bool {
        if let Some(pair) = self.pairs.pop() {
            self.examine_pair(tree, pair);
        } else if let Some(triple) = self.triples.pop().or_else(|| self.best_triples.pop()) {
            self.examine_triple(tree, triple);
        } else {
            return false;
        }
        true
    }

    /// Adds a window to the list, and removes the older windows that are a part
    /// of it.
    ///
    /// Returns the longest overlap with an older window.
    fn add_window(&mut self, window: Window) -> Window {
        // Without an overlap, this window has no fixes.
        let mut overlap = Window {
            start: window.finish,
            finish: window.finish - 1,
        };
        while let Some(&older) = self.windows.last() {
            let common = Window {
                start: older.start.max(window.start),
                finish: older.finish,
            };
            if common.len() > overlap.len() {
                overlap = common;
            }
            if older.start < window.start {
                break;
            }
            self.windows.pop();
        }
        self.windows.push(window);
        overlap
    }
}
