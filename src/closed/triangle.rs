//! The search for the largest FAI triangle.

use super::tree::{Node, NodeId, Tree};
use super::{Candidate, ClosedRoutes, Search, Stage, Window};
use crate::RouteSet;

/// The possible gain in meters that the search ignores.
///
/// A larger value makes the search faster, but the result is less accurate. The
/// required accuracy is 1 m. The rest covers the rounding errors.
pub const SEARCH_TOLERANCE: f64 = 0.9;

/// The perimeter in meters from which the bounds from the center are not worth
/// their time.
pub const MIN_REMOTE_PERIMETER: f64 = 70_000.;

/// The largest number of turnpoints outside the settled window for which the
/// search starts with each of them separately.
const MAX_SEPARATE_TURNPOINTS: u32 = 32;

/// The largest number of triples in [`Search::best_triples`].
///
/// All further triples go to [`Search::triples`]. The limit has an effect
/// on time and memory, but not on the result.
const MAX_BEST_TRIPLES: usize = 2048;

/// One variant of the shape rule for FAI triangles.
struct Shape {
    /// The perimeter in meters from which the variant applies.
    min_perimeter: f64,
    /// The smallest length of a leg in percent of the perimeter.
    min_leg: f64,
    /// The largest length of a leg in percent of the perimeter.
    max_leg: f64,
}

/// The permitted shapes.
///
/// The rule of the second one has no limit for the longest leg. The value
/// results from the limit for the two other legs.
const SHAPES: [Shape; 2] = [
    Shape {
        min_perimeter: 500_000.,
        min_leg: 25.,
        max_leg: 45.,
    },
    Shape {
        min_perimeter: 0.,
        min_leg: 28.,
        max_leg: 44.,
    },
];

/// Returns `true` if a triangle with these legs in meters obeys the shape rule.
fn is_valid_shape(legs: [f64; 3]) -> bool {
    let perimeter = legs.iter().sum::<f64>();
    SHAPES.iter().any(|shape| {
        perimeter >= shape.min_perimeter
            && 100. * min(legs) >= shape.min_leg * perimeter
            && 100. * max(legs) <= shape.max_leg * perimeter
    })
}

/// Returns an upper bound in meters for the perimeters of valid triangles with
/// the given bounds for each leg.
///
/// Returns `None` if no such triangle is valid. The first shape permits all
/// triangles of the second one, so its bound is enough if it applies.
fn max_perimeter(legs: [[f64; 2]; 3]) -> Option<f64> {
    SHAPES.iter().find_map(|shape| shape.max_perimeter(legs))
}

impl Shape {
    /// Returns an upper bound in meters for the perimeters of triangles with
    /// this shape.
    ///
    /// Let p be the perimeter. A leg has at least the length `min_leg * p`, so
    /// each leg limits p. Two legs together have at least the length
    /// `(1 - max_leg) * p`, so each pair of legs also limits p.
    ///
    /// Returns `None` if a leg is too long for this bound, or if two legs leave
    /// too little for the third one.
    fn max_perimeter(&self, legs: [[f64; 2]; 3]) -> Option<f64> {
        let [min_leg, max_leg] = [self.min_leg / 100., self.max_leg / 100.];
        let low = legs.map(|[low, _]| low);
        let high = legs.map(|[_, high]| high);
        let sum = high.iter().sum::<f64>();
        let two_shortest = sum - max(high);
        let perimeter = sum
            .min(min(high) / min_leg)
            .min(two_shortest / (1. - max_leg));

        let two_longest = low.iter().sum::<f64>() - min(low);
        let is_possible = perimeter >= self.min_perimeter
            && max(low) <= max_leg * perimeter
            && two_longest <= (1. - min_leg) * perimeter;
        is_possible.then_some(perimeter)
    }
}

fn min([a, b, c]: [f64; 3]) -> f64 {
    a.min(b).min(c)
}

fn max([a, b, c]: [f64; 3]) -> f64 {
    a.max(b).max(c)
}

impl ClosedRoutes {
    /// Starts the search for triangles in a new window that are not in the
    /// settled part of it.
    ///
    /// Also updates the [center](super::tree::Tree#center). The search for an
    /// out-and-return uses it too, so this occurs for each selection.
    pub(super) fn search_triangles(&mut self, window: Window, settled: Window) {
        let new_fixes = window.len() - settled.len();
        self.search.use_radius = self.search.perimeter < MIN_REMOTE_PERIMETER;
        if self.search.use_radius && self.needs_new_center(new_fixes) {
            self.move_center(window);
        }
        self.search.add_triples(&self.tree, window, settled);
    }

    /// Returns `true` if the current center is probably far from the middle of
    /// the routes.
    ///
    /// An update needs time proportional to the number of fixes. It is thus
    /// rare, except after a large change. The limits are the result of
    /// measurements.
    fn needs_new_center(&self, new_fixes: u32) -> bool {
        let last = self.tree.len() - 1;
        let is_large_change = new_fixes > MAX_SEPARATE_TURNPOINTS;
        let is_outdated = 4 * last > 5 * self.centered_fixes || last > self.centered_fixes + 768;
        last >= 2 * self.centered_fixes || (is_large_change && is_outdated)
    }
}

impl Search {
    /// Adds the triples for the triangles in a new window that are not in the
    /// settled part of it.
    pub(super) fn add_triples(&mut self, tree: &Tree, window: Window, settled: Window) {
        if !self.selected.contains(RouteSet::TRIANGLE) {
            return;
        }

        let new_fixes = window.len() - settled.len();
        let root = tree.root();
        if new_fixes > MAX_SEPARATE_TURNPOINTS {
            self.best_triples.push(Candidate::unbounded([root; 3]));
            return;
        }
        let before = window.start..settled.start;
        let after = settled.finish + 1..=window.finish;
        let triples = before
            .chain(after)
            .map(|fix| Candidate::unbounded([NodeId::leaf(fix), root, root]));
        self.triples.extend(triples);
    }

    /// Returns the perimeter in meters that the bound of a triple must exceed.
    fn required_perimeter(&self) -> f64 {
        self.perimeter + SEARCH_TOLERANCE
    }

    /// Searches three nodes for turnpoints of a larger triangle.
    ///
    /// The nodes have no order. A triangle has the same perimeter and shape for
    /// each order of its turnpoints, so the search sorts them at the end.
    pub(super) fn examine_triple(&mut self, tree: &Tree, triple: Candidate<3>) {
        if triple.bound <= self.required_perimeter() {
            return;
        }
        let nodes = triple.nodes.map(|id| tree.node(id));
        let widest = nodes
            .iter()
            .zip(triple.nodes)
            .filter(|(node, _)| !node.is_leaf())
            .max_by(|(a, _), (b, _)| a.width().total_cmp(&b.width()));
        let Some((node, id)) = widest else {
            self.offer_triangle(tree, nodes.map(|node| node.first));
            return;
        };

        // The triple can contain this node more than one time. The order does
        // not matter, so each number of turnpoints in the right child needs
        // only one part.
        let [left, right] = node.children;
        let previous = self.triples.len();
        let can_queue = previous == 0;
        let mut part = triple
            .nodes
            .map(|node| if node == id { left } else { node });
        self.add_triple(tree, part, can_queue);
        for (i, node) in triple.nodes.into_iter().enumerate() {
            if node == id {
                part[i] = right;
                self.add_triple(tree, part, can_queue);
            }
        }
        // The search examines the last triple first.
        self.triples[previous..].sort_unstable();
    }

    /// Adds a triple to the search, unless it cannot contain a larger triangle.
    ///
    /// `can_queue` permits to add it to the triples with the largest bounds.
    fn add_triple(&mut self, tree: &Tree, ids: [NodeId; 3], can_queue: bool) {
        let nodes = ids.map(|id| tree.node(id));
        if !self.can_be_new(nodes) {
            return;
        }
        let [a, b, c] = nodes;
        let legs = [a.distances(b), b.distances(c), a.distances(c)];
        let Some(mut bound) = max_perimeter(legs) else {
            return;
        };
        let required = self.required_perimeter();
        if self.use_radius && bound > required {
            let longest_leg = max(legs.map(|[_, high]| high));
            let max_perimeter = tree.max_perimeter_by_radius(nodes, longest_leg);
            bound = bound.min(max_perimeter);
        }
        if bound <= required {
            return;
        }

        let triple = Candidate { nodes: ids, bound };
        let is_promising = bound > 1.1 * self.perimeter;
        if can_queue && is_promising && self.best_triples.len() < MAX_BEST_TRIPLES {
            self.best_triples.push(triple);
        } else {
            self.triples.push(triple);
        }
    }

    /// Returns `false` if the time ranges of three nodes show that they contain
    /// no triangle that the search has to examine.
    fn can_be_new(&self, nodes: [&Node; 3]) -> bool {
        match self.stage {
            Stage::SearchNewWindow { window, settled }
            | Stage::SearchOpenRoutes { window, settled } => {
                nodes.iter().all(|node| node.last >= window.start)
                    && nodes.iter().any(|node| {
                        node.first.max(window.start) < settled.start || node.last > settled.finish
                    })
            }
            _ => {
                // The first turnpoint is not after this fix, and the last one
                // is not before the other one.
                let [a, b, c] = nodes;
                let first = a.last.min(b.last).min(c.last);
                let last = a.first.max(b.first).max(c.first);
                self.window_around(first, last).is_some()
            }
        }
    }

    /// Returns a window that contains the fixes from `first` to `last`.
    ///
    /// During the search for a new window, `first` must not be before its
    /// start, and the result is this window.
    fn window_around(&self, first: u32, last: u32) -> Option<Window> {
        if let Stage::SearchNewWindow { window, .. } | Stage::SearchOpenRoutes { window, .. } =
            self.stage
        {
            return (first >= window.start).then_some(window);
        }
        // Of all windows that start early enough, the last one has the latest
        // finish.
        let count = self.windows.partition_point(|window| window.start <= first);
        let window = *self.windows[..count].last()?;
        (window.finish >= last).then_some(window)
    }

    /// Stores the triangle of three fixes if it is valid and larger than the
    /// best known one.
    fn offer_triangle(&mut self, tree: &Tree, mut turnpoints: [u32; 3]) {
        turnpoints.sort_unstable();
        let [a, b, c] = turnpoints;
        if a == b || b == c {
            return;
        }
        let Some(window) = self.window_around(a, c) else {
            return;
        };
        let legs = [(a, b), (b, c), (a, c)].map(|(a, b)| tree.distance(a, b));
        let perimeter = legs.iter().sum();
        if perimeter > self.perimeter && is_valid_shape(legs) {
            self.perimeter = perimeter;
            self.triangle = Some([window.start, a, b, c, window.finish]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use claims::{assert_ge, assert_none, assert_some};

    #[test]
    fn limits_of_the_shape_rule_are_valid() {
        assert!(is_valid_shape([28., 44., 28.]));
        assert!(!is_valid_shape([27.999, 44., 28.001]));
        assert!(is_valid_shape([125_000., 150_000., 225_000.]));
        assert!(!is_valid_shape([125_000., 150_000., 224_999.]));
        assert!(!is_valid_shape([124_999., 160_001., 215_000.]));
        assert!(!is_valid_shape([125_000., 149_999., 225_001.]));
    }

    #[test]
    fn bounds_contain_valid_triangles() {
        for legs in [
            [28., 44., 28.],
            [125_000., 150_000., 225_000.],
            [140_000., 140_000., 220_000.],
        ] {
            let bound = max_perimeter(legs.map(|leg| [leg - 0.001, leg + 0.001]));
            assert_ge!(assert_some!(bound), legs.iter().sum());
        }
    }

    #[test]
    fn bounds_exclude_invalid_shapes() {
        for legs in [
            [27., 45., 28.],
            [20_000., 40_000., 40_000.],
            [125_000., 140_000., 230_000.],
        ] {
            assert_none!(max_perimeter(legs.map(|leg| [leg - 0.001, leg + 0.001])));
        }
    }
}
