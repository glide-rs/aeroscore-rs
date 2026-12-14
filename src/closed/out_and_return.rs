//! The search for the longest outbound leg.

use super::tree::Tree;
use super::{Candidate, Search, Stage};
use crate::rules::{MAX_CLOSING_DISTANCE, max_start_altitude};

/// The length in meters of an outbound leg above which the bounds from the
/// center are not worth their time.
const MAX_LOCAL_LEG: f64 = 30_000.;

/// The best known out-and-return.
#[derive(Default)]
pub struct OutAndReturn {
    /// The indices of the start, the turnpoint, and the finish.
    pub fixes: [u32; 3],
    /// The length of the leg from the start to the turnpoint in meters.
    pub outbound: f64,
    /// The length of the leg from the turnpoint to the finish in meters.
    inbound: f64,
}

impl OutAndReturn {
    /// Returns two times the length of the longer leg in meters.
    pub fn distance(&self) -> f64 {
        2. * self.outbound.max(self.inbound)
    }
}

impl Search {
    /// Uses the new fix as finish of the best known route if this gives a
    /// shorter return leg.
    pub(super) fn update_finish(&mut self, tree: &Tree, finish: u32) {
        let [start, turnpoint, _] = self.out_and_return.fixes;
        let [start_leaf, finish_leaf] = [start, finish].map(|fix| tree.leaf(fix));
        let [shortest, _] = tree.leaf(turnpoint).distances(finish_leaf);
        if shortest < self.out_and_return.inbound && tree.can_close(start_leaf, finish_leaf) {
            let inbound = tree.distance(turnpoint, finish);
            if inbound < self.out_and_return.inbound {
                self.out_and_return.inbound = inbound;
                self.out_and_return.fixes = [start, turnpoint, finish];
            }
        }
    }

    /// Searches a pair of nodes for starts and turnpoints with a longer
    /// outbound leg.
    pub(super) fn examine_pair(&mut self, tree: &Tree, pair: Candidate<2>) {
        let longest = self.out_and_return.outbound;
        if pair.bound <= longest {
            return;
        }
        let nodes = pair.nodes.map(|id| tree.node(id));
        let [starts, turnpoints] = nodes;

        // If the earliest start and the latest turnpoint are in the wrong
        // order, all others are as well.
        let [start, turnpoint] = [starts.first, turnpoints.last];
        if start > turnpoint {
            return;
        }

        // The finish is `None` if this start and this turnpoint are not in one
        // window. Other fixes of the nodes can still be in one.
        let finish = match self.stage {
            Stage::SearchNewWindow { window, .. } => {
                let finish = tree.leaf(window.finish);
                if turnpoint < window.start || !tree.can_close(starts, finish) {
                    return;
                }
                // All pairs of these nodes were possible with the previous fix
                // as finish if each start could close there.
                let previous = tree.leaf(window.finish - 1);
                let [_, closing_distance] = starts.distances(previous);
                if turnpoint < window.finish
                    && starts.highest <= max_start_altitude(previous.lowest)
                    && closing_distance <= MAX_CLOSING_DISTANCE
                {
                    return;
                }
                let is_closed = tree.can_close(tree.leaf(start), finish);
                is_closed.then_some(window.finish)
            }
            Stage::SearchOpenRoutes { settled, .. } => {
                if turnpoint <= settled.finish {
                    return;
                }
                // An open route has no finish. The turnpoint represents it, so
                // the return leg has no length.
                Some(turnpoint)
            }
            _ => {
                // The track from the start to the finish is at least as long as
                // both legs together. The return leg is shorter than the
                // outbound leg by at most the closing distance.
                let track = f64::from(starts.longest_window) * self.longest_step;
                let max_outbound = track.min((track + MAX_CLOSING_DISTANCE) / 2.);
                if starts.last_finish < turnpoints.first || max_outbound <= longest {
                    return;
                }
                let finish = tree.leaf(start).last_finish;
                (finish >= turnpoint).then_some(finish)
            }
        };

        if self.use_radius
            && longest < MAX_LOCAL_LEG
            && tree.max_distance_by_radius(nodes) <= longest
        {
            return;
        }

        if let Some(finish) = finish
            && starts.is_one_place
            && turnpoints.is_one_place
        {
            // All other pairs of these nodes have the same length.
            self.offer_out_and_return(tree, [start, turnpoint, finish]);
            return;
        }

        let split_starts =
            !starts.is_leaf() && (turnpoints.is_leaf() || starts.width() >= turnpoints.width());
        let side = usize::from(!split_starts);
        let mut parts = nodes[side].children.map(|child| {
            let mut ids = pair.nodes;
            ids[side] = child;
            let [starts, turnpoints] = ids.map(|id| tree.node(id));
            let [_, bound] = starts.distances(turnpoints);
            Candidate { nodes: ids, bound }
        });
        // The search examines the last part first.
        parts.sort_unstable();
        let parts = parts.into_iter().filter(|part| part.bound > longest);
        self.pairs.extend(parts);
    }

    /// Stores a route if its outbound leg is longer than the best known one.
    ///
    /// `fixes` are the start, the turnpoint, and any possible finish.
    fn offer_out_and_return(&mut self, tree: &Tree, fixes: [u32; 3]) {
        let [start, turnpoint, finish] = fixes;
        let outbound = tree.distance(start, turnpoint);
        if outbound <= self.out_and_return.outbound {
            return;
        }
        let (finish, inbound) = match self.stage {
            // The route was not possible with an earlier finish.
            Stage::SearchNewWindow { .. } => (finish, tree.distance(turnpoint, finish)),
            Stage::SearchOpenRoutes { .. } => (finish, 0.),
            _ => tree.nearest_finish(start, turnpoint, finish),
        };
        self.out_and_return = OutAndReturn {
            fixes: [start, turnpoint, finish],
            outbound,
            inbound,
        };
    }
}
