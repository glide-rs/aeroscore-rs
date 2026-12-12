//! The best out-and-return of a growing flight.
//!
//! This is a *closed* route: the finish is at most [`MAX_CLOSING_DISTANCE`]
//! away from the start. The 1000 m rule also applies to it. A [`Window`] is
//! the part of the flight from a start to a finish that obey both rules.
//!
//! [`MAX_CLOSING_DISTANCE`]: crate::rules::MAX_CLOSING_DISTANCE
//!
//! An out-and-return has one turnpoint. The best one has the longest *outbound
//! leg* from the start to the turnpoint. Its finish is the one with the
//! shortest *return leg* from the turnpoint to the finish. The distance is two
//! times the longer leg.
//!
//! The distance is thus not the quantity that the search maximizes. A later
//! finish with a shorter return leg can make the distance smaller.
//!
//! # Search
//!
//! The [`Tree`] groups fixes by their place. A *candidate* is a combination of
//! two nodes, for all routes that use one fix from each node. A search starts
//! with the root in each position. It drops a candidate if an upper bound shows
//! that no route in it is better than the best known one, or if the time ranges
//! of the nodes exclude all windows. Otherwise, it splits a node and examines
//! the parts, down to single fixes.
//!
//! Nodes at the same place can overlap in time. The time ranges then exclude
//! less, but they never exclude a valid route. At single fixes, all checks are
//! exact.
//!
//! # Stages
//!
//! The first calculation processes all fixes so far together. It finds the
//! latest finish for each start. A route is possible if its turnpoint is not
//! after the latest finish of its start. One search then covers all windows.
//!
//! Each later fix is the finish of one new window, from the earliest possible
//! start to this fix. All other new windows are parts of it. A new search is
//! only necessary for routes that were not possible with an earlier finish. A
//! longer outbound leg always belongs to such a route, because the search for
//! the earlier finish would have found it otherwise.
//!
//! New fixes wait until the active search is complete, so the tree does not
//! change during a search.
//!
//! # Accuracy
//!
//! The outbound leg is the longest one, except for rounding errors.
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
//! need time proportional to n². Recorded flights, long waits, and repeated
//! circles usually need some microseconds.

mod out_and_return;
#[cfg(test)]
mod tests;
mod tree;

use crate::Fix;
use out_and_return::OutAndReturn;
use std::cmp::Ordering;
use tree::{NodeId, Tree};

/// Finds the best out-and-return.
pub struct ClosedRoutes {
    tree: Tree,
    stage: Stage,
    /// The windows that are not a part of another window, in time order.
    ///
    /// Used only in the first calculation.
    windows: Vec<Window>,

    /// The pairs that the search for an out-and-return has to examine, with the
    /// next one at the end.
    pairs: Vec<Candidate<2>>,
    /// An upper bound in meters for the distance between consecutive fixes.
    ///
    /// Used only in the first calculation.
    longest_step: f64,
    out_and_return: OutAndReturn,

    /// The number of fixes at the last update of the [center](Tree#center).
    centered_fixes: u32,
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
    SearchNewWindow { window: Window },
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
    pub fn new() -> Self {
        Self {
            tree: Tree::new(),
            stage: Stage::IndexFixes,
            windows: Vec::new(),
            pairs: Vec::new(),
            longest_step: 0.,
            out_and_return: OutAndReturn::default(),
            centered_fixes: 0,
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
        let is_searching = match self.stage {
            Stage::IndexFixes => !self.tree.fixes().is_empty(),
            Stage::FindFinishes { .. } => true,
            Stage::SearchAllWindows | Stage::SearchNewWindow { .. } => !self.pairs.is_empty(),
        };
        !is_searching && self.tree.is_complete()
    }

    /// Returns the distance in meters of the best known out-and-return, and the
    /// indices of its start, turnpoint, and finish.
    ///
    /// Also before the calculation is complete, the route obeys all rules. But
    /// a finish with a shorter return leg can exist. There must be at least one
    /// fix.
    pub fn out_and_return(&self) -> (f64, [usize; 3]) {
        let route = &self.out_and_return;
        (route.distance(), route.fixes.map(|fix| fix as usize))
    }

    /// Does one small part of the calculation.
    ///
    /// The calculation must not be [final](Self::is_final).
    pub fn step(&mut self) {
        if let Some(pair) = self.pairs.pop() {
            self.examine_pair(pair);
        } else {
            match self.stage {
                Stage::IndexFixes if !self.tree.is_complete() => {
                    self.tree.index_next_fix();
                }
                Stage::IndexFixes => self.stage = Stage::FindFinishes { start: 0 },
                Stage::FindFinishes { start } if start < self.tree.len() => {
                    self.find_finish(start);
                    self.stage = Stage::FindFinishes { start: start + 1 };
                }
                Stage::FindFinishes { .. } => self.search_all_windows(),
                Stage::SearchAllWindows | Stage::SearchNewWindow { .. } => self.add_fix(),
            }
        }
    }

    /// Finds the latest finish for a start of the first calculation.
    fn find_finish(&mut self, start: u32) {
        let finish = self.tree.latest_finish(start);
        self.tree.set_last_finish(start, finish);
        if self.windows.last().is_none_or(|last| last.finish < finish) {
            self.windows.push(Window { start, finish });
        }
        if start > 0 {
            let [previous, fix] = [start - 1, start].map(|fix| self.tree.leaf(fix));
            let [_, step] = previous.distances(fix);
            self.longest_step = self.longest_step.max(step);
        }
    }

    fn search_all_windows(&mut self) {
        self.stage = Stage::SearchAllWindows;
        self.tree.update_branches();

        let longest_window = self.windows.iter().max_by_key(|window| window.len());
        if let Some(&window) = longest_window {
            self.move_center(window);
            let root = self.tree.root();
            self.pairs.push(Candidate::unbounded([root; 2]));
            // The search examines this pair first. It usually finds a long
            // outbound leg, which then excludes many other pairs.
            let start = NodeId::leaf(window.start);
            self.pairs.push(Candidate::unbounded([start, root]));
        }
    }

    /// Adds one fix after the first calculation, and starts the search for the
    /// routes that it makes possible.
    fn add_fix(&mut self) {
        let finish = self.tree.index_next_fix();
        let start = self.tree.earliest_start(finish);
        self.update_finish(finish);

        let window = Window { start, finish };
        self.stage = Stage::SearchNewWindow { window };
        if start < finish {
            // An update needs time proportional to the number of fixes.
            if finish >= 2 * self.centered_fixes {
                self.move_center(window);
            }
            self.pairs.push(Candidate::unbounded([self.tree.root(); 2]));
        }
    }

    /// Moves the center to the middle of a window.
    fn move_center(&mut self, window: Window) {
        self.tree.move_center(window.start, window.finish);
        self.centered_fixes = self.tree.len();
    }
}
