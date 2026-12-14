//! A spatial index of the fixes of a growing flight.
//!
//! The [`Tree`] is a binary radix tree. The *key* of a fix consists of the
//! interleaved bits of its three coordinates, followed by the bits of its
//! index. The index separates fixes at the same place. A branch splits its
//! fixes at the highest bit in which their keys differ, so its depth is at most
//! the number of key bits, also if all fixes are at one place.
//!
//! Each [`Node`] summarizes its fixes. The summary gives bounds for all routes
//! that use any fix of the node.
//!
//! # Coordinates
//!
//! The axes point to the east, to the north, and up at the first fix. The boxes
//! of the nodes are then flat for flights of usual size. A constant offset
//! makes all coordinates positive, so the order of their bits is the order of
//! their values. Rotation and offset do not change the chords between the
//! fixes. The index therefore also works at the poles and the antimeridian.

use crate::Fix;
use crate::geodesic::{Ellipsoid, Position, max_distance};
use crate::rules::{MAX_CLOSING_DISTANCE, max_start_altitude};

/// The length in meters that covers the rounding errors of a chord or radius.
///
/// The spacing of `f64` values at the size of the coordinates is below 4 nm.
const PADDING: f64 = 0.000_01;

/// The offset in meters that makes all coordinates positive.
///
/// It is larger than the radius of the earth.
const COORDINATE_OFFSET: f64 = 16_777_216.;

/// The number of key bits for the index of a fix.
const INDEX_BITS: u32 = u32::BITS;

/// The index of a [`Node`] in its [`Tree`].
///
/// Indices of nodes and fixes have only 32 bits, because the nodes need most of
/// the memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NodeId(u32);

impl NodeId {
    /// Returns the node that contains only the fix at the index `fix`.
    ///
    /// The first fix adds a leaf to the tree. Each further fix adds a leaf and
    /// then a branch.
    pub fn leaf(fix: u32) -> Self {
        Self((2 * fix).saturating_sub(1))
    }
}

/// A group of fixes that are close to each other.
///
/// The group is a *leaf* if it has one fix, and a *branch* otherwise.
#[derive(Clone, Copy)]
pub struct Node {
    /// The lowest coordinates of the fixes in meters.
    low: [f64; 3],
    /// The highest coordinates of the fixes in meters.
    high: [f64; 3],
    /// An upper bound for the squared distance of the fixes to the center of
    /// the [tree](Tree) in m².
    radius_squared: f64,
    /// The index of the earliest fix.
    pub first: u32,
    /// The index of the latest fix.
    pub last: u32,
    /// The lowest altitude in meters.
    pub lowest: i32,
    /// The highest altitude in meters.
    pub highest: i32,
    /// The two parts of a branch. Not used in a leaf.
    pub children: [NodeId; 2],
    /// The key bit that separates the children, counted from 1 for the least
    /// significant bit, or 0 for a leaf.
    level: u32,
    /// The latest finish of all routes that start in the node.
    ///
    /// Set only by [`Tree::set_last_finish()`] and [`Tree::update_branches()`].
    pub last_finish: u32,
    /// The largest difference between the index of a start in the node and the
    /// index of its latest finish.
    ///
    /// Set together with [`Self::last_finish`].
    pub longest_window: u32,
    /// `true` if all fixes have the same latitude and longitude.
    pub is_one_place: bool,
}

impl Node {
    fn new(fix: u32, coordinates: [f64; 3], altitude: i32, radius_squared: f64) -> Self {
        Self {
            low: coordinates,
            high: coordinates,
            radius_squared,
            first: fix,
            last: fix,
            lowest: altitude,
            highest: altitude,
            children: [NodeId::leaf(fix); 2],
            level: 0,
            last_finish: fix,
            longest_window: 0,
            is_one_place: true,
        }
    }

    pub fn is_leaf(&self) -> bool {
        self.level == 0
    }

    /// Returns the longest edge of the bounding box in meters.
    pub fn width(&self) -> f64 {
        let [x, y, z] = [0, 1, 2].map(|i| self.high[i] - self.low[i]);
        x.max(y).max(z)
    }

    /// Returns a lower and an upper bound in meters for the distances between
    /// the fixes of two nodes.
    ///
    /// The chord is never longer than the geodesic, so the shortest chord
    /// between the boxes is a lower bound. [`max_distance()`] of the longest
    /// chord is an upper bound. The lower bound can be slightly below 0.
    #[inline]
    pub fn distances(&self, other: &Self) -> [f64; 2] {
        let mut shortest = 0.;
        let mut longest = 0.;
        for i in 0..3 {
            let a = self.high[i] - other.low[i];
            let b = other.high[i] - self.low[i];
            // The smaller one is negative if there is a gap between the boxes.
            shortest += a.min(b).min(0.).powi(2);
            longest += a.max(b).powi(2);
        }
        [
            shortest.sqrt() - PADDING,
            max_distance(longest.sqrt() + PADDING),
        ]
    }

    /// Returns the highest key bit that differs between the fixes of the node
    /// and `leaf`, if it is above the [level](Self::level) of the node.
    ///
    /// Otherwise, returns any bit up to this level. All fixes of a node have
    /// the same higher bits, so the lowest coordinates can represent them.
    fn split_level(&self, leaf: &Self) -> u32 {
        let position = (0..3)
            .filter_map(|axis| {
                let difference = self.low[axis].to_bits() ^ leaf.low[axis].to_bits();
                let bit = difference.checked_ilog2()?;
                Some(INDEX_BITS + 1 + 3 * bit + axis as u32)
            })
            .max();
        position.unwrap_or_else(|| INDEX_BITS - (self.first ^ leaf.first).leading_zeros())
    }

    /// Returns the child index for a leaf in a branch with the given level.
    fn side(&self, level: u32) -> usize {
        let bit = match level.checked_sub(INDEX_BITS + 1) {
            Some(bit) => self.low[bit as usize % 3].to_bits() >> (bit / 3),
            None => u64::from(self.first >> (level - 1)),
        };
        (bit & 1) as usize
    }

    /// Adds a later fix to the summary.
    fn include(&mut self, leaf: &Self, is_same_place: bool) {
        for i in 0..3 {
            self.low[i] = self.low[i].min(leaf.low[i]);
            self.high[i] = self.high[i].max(leaf.high[i]);
        }
        self.radius_squared = self.radius_squared.max(leaf.radius_squared);
        self.last = leaf.last;
        self.lowest = self.lowest.min(leaf.lowest);
        self.highest = self.highest.max(leaf.highest);
        self.is_one_place &= is_same_place;
    }
}

/// The fixes of a flight, and a spatial index of the first ones.
///
/// The index gets each fix in a separate step. The nodes of an active search
/// thus stay the same when the flight gets new fixes.
///
/// # Center
///
/// The boxes alone give poor bounds for a flight that repeats a circle: each
/// leg of a triangle can be almost as long as the diameter, but not all three
/// at once. The distances of the fixes to a common *center* limit all legs
/// together. The bounds are correct for each center. They are closest if it is
/// in the middle of the route.
pub struct Tree {
    ellipsoid: Ellipsoid,
    fixes: Vec<Fix>,
    nodes: Vec<Node>,
    root: NodeId,
    /// The directions of the coordinates.
    axes: [[f64; 3]; 3],
    /// The coordinates of the center in meters.
    center: [f64; 3],
}

impl Tree {
    pub fn new() -> Self {
        Self {
            ellipsoid: Ellipsoid::wgs84(),
            fixes: Vec::new(),
            nodes: Vec::new(),
            root: NodeId(0),
            axes: [[0.; 3]; 3],
            center: [0.; 3],
        }
    }

    /// Adds a fix to the flight, but not to the index.
    pub fn push(&mut self, fix: Fix) {
        self.fixes.push(fix);
    }

    pub fn fixes(&self) -> &[Fix] {
        &self.fixes
    }

    /// Returns the number of fixes in the index.
    pub fn len(&self) -> u32 {
        // One node for the first fix, and two nodes for each further one
        self.nodes.len().div_ceil(2) as u32
    }

    /// Returns `true` if the index contains all fixes of the flight.
    pub fn is_complete(&self) -> bool {
        self.len() as usize == self.fixes.len()
    }

    /// Returns the node with all fixes of the index.
    pub fn root(&self) -> NodeId {
        self.root
    }

    pub fn node(&self, id: NodeId) -> &Node {
        &self.nodes[id.0 as usize]
    }

    fn node_mut(&mut self, id: NodeId) -> &mut Node {
        &mut self.nodes[id.0 as usize]
    }

    pub fn leaf(&self, fix: u32) -> &Node {
        self.node(NodeId::leaf(fix))
    }

    /// Returns the geodesic distance between two fixes in meters.
    pub fn distance(&self, a: u32, b: u32) -> f64 {
        let [a, b] = [a, b].map(|i| &self.fixes[i as usize]);
        self.ellipsoid.distance(a, b)
    }

    /// Adds the next fix of the flight to the index of the tree, and
    /// returns its index in the flight.
    ///
    /// The index must not be [complete](Self::is_complete).
    pub fn index_next_fix(&mut self) -> u32 {
        let index = self.len();
        let fix = self.fixes[index as usize];
        if index == 0 {
            self.axes = local_axes(&fix);
        }
        let leaf = self.new_leaf(index, &fix);
        self.nodes.push(leaf);
        if index > 0 {
            self.insert(leaf);
        }
        index
    }

    fn new_leaf(&self, index: u32, fix: &Fix) -> Node {
        let position = Position::from(fix);
        let coordinates = self
            .axes
            .map(|axis| COORDINATE_OFFSET + position.along(axis));
        let radius_squared = radius_squared(coordinates, self.center);
        Node::new(index, coordinates, fix.altitude(), radius_squared)
    }

    /// Connects a new leaf with the older nodes.
    fn insert(&mut self, leaf: Node) {
        let fix = self.fixes[leaf.first as usize];
        let mut parent = None;
        let mut current = self.root;
        loop {
            let node = &mut self.nodes[current.0 as usize];
            let first = self.fixes[node.first as usize];
            let is_same_place =
                first.latitude() == fix.latitude() && first.longitude() == fix.longitude();

            let level = node.split_level(&leaf);
            if level > node.level {
                let mut branch = *node;
                branch.include(&leaf, is_same_place);
                branch.level = level;
                branch.children = [current; 2];
                branch.children[leaf.side(level)] = NodeId::leaf(leaf.first);

                let id = NodeId(self.nodes.len() as u32);
                self.nodes.push(branch);
                match parent {
                    Some((parent, side)) => self.node_mut(parent).children[side] = id,
                    None => self.root = id,
                }
                return;
            }

            node.include(&leaf, is_same_place);
            let side = leaf.side(node.level);
            parent = Some((current, side));
            current = node.children[side];
        }
    }

    /// Returns `false` if no start in one node can have a finish in the other
    /// one.
    ///
    /// This checks the closing distance and the 1000 m rule, but not the time
    /// order. The result is exact for two leaves.
    pub fn can_close(&self, starts: &Node, finishes: &Node) -> bool {
        if starts.lowest > max_start_altitude(finishes.highest) {
            return false;
        }
        let [shortest, longest] = starts.distances(finishes);
        if shortest > MAX_CLOSING_DISTANCE {
            return false;
        }
        longest <= MAX_CLOSING_DISTANCE
            || !starts.is_leaf()
            || !finishes.is_leaf()
            || self.distance(starts.first, finishes.first) <= MAX_CLOSING_DISTANCE
    }

    /// Returns the earliest start for a finish.
    ///
    /// The finish must be the latest fix of the index. It is the result if
    /// there is no earlier start.
    pub fn earliest_start(&self, finish: u32) -> u32 {
        self.earliest_start_in(self.root, self.leaf(finish), finish)
    }

    fn earliest_start_in(&self, id: NodeId, finish: &Node, earliest: u32) -> u32 {
        let starts = self.node(id);
        if starts.first >= earliest || !self.can_close(starts, finish) {
            return earliest;
        }
        if starts.is_leaf() {
            return starts.first;
        }
        let mut children = starts.children;
        children.sort_unstable_by_key(|&child| self.node(child).first);
        children.iter().fold(earliest, |earliest, &child| {
            self.earliest_start_in(child, finish, earliest)
        })
    }

    /// Returns the latest finish for a start.
    ///
    /// It is the start itself if there is no later finish.
    pub fn latest_finish(&self, start: u32) -> u32 {
        self.latest_finish_in(self.root, self.leaf(start), start)
    }

    fn latest_finish_in(&self, id: NodeId, start: &Node, latest: u32) -> u32 {
        let finishes = self.node(id);
        if finishes.last <= latest || !self.can_close(start, finishes) {
            return latest;
        }
        if finishes.is_leaf() {
            return finishes.first;
        }
        let mut children = finishes.children;
        children.sort_unstable_by_key(|&child| std::cmp::Reverse(self.node(child).last));
        children.iter().fold(latest, |latest, &child| {
            self.latest_finish_in(child, start, latest)
        })
    }

    /// Returns the finish with the shortest distance to a turnpoint, and this
    /// distance in meters.
    ///
    /// `finish` must be a possible finish for `start` at or after the
    /// turnpoint. It is the result if no other finish is closer.
    pub fn nearest_finish(&self, start: u32, turnpoint: u32, finish: u32) -> (u32, f64) {
        let nearest = (finish, self.distance(turnpoint, finish));
        self.nearest_finish_in(self.root, start, turnpoint, nearest)
    }

    fn nearest_finish_in(
        &self,
        id: NodeId,
        start: u32,
        turnpoint: u32,
        nearest: (u32, f64),
    ) -> (u32, f64) {
        let finishes = self.node(id);
        let [shortest, _] = finishes.distances(self.leaf(turnpoint));
        if finishes.last < turnpoint
            || shortest.max(0.) >= nearest.1
            || !self.can_close(self.leaf(start), finishes)
        {
            return nearest;
        }
        if finishes.is_leaf() {
            let distance = self.distance(turnpoint, finishes.first);
            return if distance < nearest.1 {
                (finishes.first, distance)
            } else {
                nearest
            };
        }
        finishes.children.iter().fold(nearest, |nearest, &child| {
            self.nearest_finish_in(child, start, turnpoint, nearest)
        })
    }

    /// Returns the fix that is nearest to a place, from the first fix to `last`.
    ///
    /// Of several fixes at the same distance, the result is the lowest one. The
    /// place does not have to be a fix of the index.
    pub fn nearest_start(&self, place: &Fix, last: u32) -> u32 {
        let leaf = self.new_leaf(0, place);
        let nearest = (f64::INFINITY, i32::MAX, 0);
        let (_, _, start) = self.nearest_start_in(self.root, (place, &leaf), last, nearest);
        start
    }

    /// Returns the smallest combination of the distance in meters, the altitude
    /// in meters, and the index of a fix.
    fn nearest_start_in(
        &self,
        id: NodeId,
        place: (&Fix, &Node),
        last: u32,
        nearest: (f64, i32, u32),
    ) -> (f64, i32, u32) {
        let starts = self.node(id);
        let (fix, leaf) = place;
        let [shortest, _] = starts.distances(leaf);
        if starts.first > last || shortest >= nearest.0 {
            return nearest;
        }
        if starts.is_one_place {
            let first = &self.fixes[starts.first as usize];
            let distance = self.ellipsoid.distance(fix, first);
            let lowest = (distance, starts.lowest, starts.first);
            if lowest >= nearest {
                return nearest;
            }
            if starts.is_leaf() {
                return lowest;
            }
        }
        let mut children = starts.children;
        children.sort_unstable_by(|&a, &b| {
            let [a, b] = [a, b].map(|child| self.node(child).distances(leaf)[0]);
            a.total_cmp(&b)
        });
        children.iter().fold(nearest, |nearest, &child| {
            self.nearest_start_in(child, place, last, nearest)
        })
    }

    /// Stores the latest finish of a start.
    ///
    /// [`Self::update_branches()`] then has to update the branches.
    pub fn set_last_finish(&mut self, start: u32, finish: u32) {
        let leaf = self.node_mut(NodeId::leaf(start));
        leaf.last_finish = finish;
        leaf.longest_window = finish - start;
    }

    /// Combines [`Node::last_finish`] and [`Node::longest_window`] of the
    /// leaves in all branches.
    pub fn update_branches(&mut self) {
        self.update_branch(self.root);
    }

    fn update_branch(&mut self, id: NodeId) -> [u32; 2] {
        let node = *self.node(id);
        if node.is_leaf() {
            return [node.last_finish, node.longest_window];
        }
        let [a, b] = node.children.map(|child| self.update_branch(child));
        let [last_finish, longest_window] = [a[0].max(b[0]), a[1].max(b[1])];
        let node = self.node_mut(id);
        node.last_finish = last_finish;
        node.longest_window = longest_window;
        [last_finish, longest_window]
    }

    /// Moves the [center](Self#center) to the middle of the fixes from `first`
    /// to `last`.
    pub fn move_center(&mut self, first: u32, last: u32) {
        let mut group = *self.leaf(first);
        for fix in first + 1..=last {
            group.include(self.leaf(fix), false);
        }
        self.center = [0, 1, 2].map(|i| (group.low[i] + group.high[i]) / 2.);
        self.update_radius(self.root);
    }

    fn update_radius(&mut self, id: NodeId) -> f64 {
        let node = *self.node(id);
        let radius_squared = if node.is_leaf() {
            radius_squared(node.low, self.center)
        } else {
            let [a, b] = node.children.map(|child| self.update_radius(child));
            a.max(b)
        };
        self.node_mut(id).radius_squared = radius_squared;
        radius_squared
    }

    /// Returns an upper bound in meters for the distances between the fixes of
    /// two nodes that uses the [center](Self#center).
    ///
    /// For positions x and y relative to the center,
    /// `|x - y|² = 2 (|x|² + |y|²) - |x + y|²`. The radii limit the first term,
    /// and the boxes limit the sum in the second one.
    #[inline]
    pub fn max_distance_by_radius(&self, nodes: [&Node; 2]) -> f64 {
        let chord_squared = self.sum_of_squared_chords(nodes);
        max_distance(chord_squared.sqrt() + PADDING)
    }

    /// Returns an upper bound in meters for the perimeters of triangles with
    /// one turnpoint in each node that uses the [center](Self#center).
    ///
    /// `longest_leg` must be an upper bound in meters for each leg.
    ///
    /// For positions x, y, and z relative to the center,
    /// `|x - y|² + |y - z|² + |z - x|² = 3 (|x|² + |y|² + |z|²) - |x + y + z|²`.
    /// The sum of the three chords is at most the square root of three times
    /// this value (Cauchy-Schwarz inequality). On a circle around the center,
    /// this is the perimeter of the equilateral triangle.
    ///
    /// The difference between [`max_distance()`] and the chord increases with
    /// the chord. Three times the difference for `longest_leg` is thus enough
    /// for the three legs.
    #[inline]
    pub fn max_perimeter_by_radius(&self, nodes: [&Node; 3], longest_leg: f64) -> f64 {
        let chords = (3. * self.sum_of_squared_chords(nodes)).sqrt();
        chords + 3. * (max_distance(longest_leg) - longest_leg + 2. * PADDING)
    }

    /// Returns an upper bound in m² for the sum of the squared chords between
    /// all pairs of `N` fixes, with one fix from each node.
    #[inline]
    fn sum_of_squared_chords<const N: usize>(&self, nodes: [&Node; N]) -> f64 {
        let radii: f64 = nodes.iter().map(|node| node.radius_squared).sum();
        let mut sum = N as f64 * radii;
        for i in 0..3 {
            let center = N as f64 * self.center[i];
            let low = nodes.iter().map(|node| node.low[i]).sum::<f64>() - center;
            let high = nodes.iter().map(|node| node.high[i]).sum::<f64>() - center;
            // The distance from zero to the range of the sum
            sum -= (low.max(-high) - PADDING).max(0.).powi(2);
        }
        sum.max(0.)
    }
}

/// Returns the directions to the east, to the north, and up at a fix.
fn local_axes(fix: &Fix) -> [[f64; 3]; 3] {
    let (sin_latitude, cos_latitude) = fix.latitude().to_radians().sin_cos();
    let (sin_longitude, cos_longitude) = fix.longitude().to_radians().sin_cos();
    [
        [-sin_longitude, cos_longitude, 0.],
        [
            -sin_latitude * cos_longitude,
            -sin_latitude * sin_longitude,
            cos_latitude,
        ],
        [
            cos_latitude * cos_longitude,
            cos_latitude * sin_longitude,
            sin_latitude,
        ],
    ]
}

/// Returns an upper bound for the squared distance to the center in m².
fn radius_squared(coordinates: [f64; 3], center: [f64; 3]) -> f64 {
    let [x, y, z] = [0, 1, 2].map(|i| coordinates[i] - center[i]);
    ((x * x + y * y + z * z).sqrt() + PADDING).powi(2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{Rng, fix, traces};
    use claims::{assert_ge, assert_le};

    fn index(fixes: &[Fix]) -> Tree {
        let mut tree = Tree::new();
        for &fix in fixes {
            tree.push(fix);
        }
        while !tree.is_complete() {
            tree.index_next_fix();
        }
        tree
    }

    /// Generated flights with and without jumps over the globe.
    fn trees() -> impl Iterator<Item = (String, Tree)> {
        (0..10).flat_map(|seed| {
            let mut rng = Rng::new(seed);
            traces::scenarios(seed, 100)
                .into_iter()
                .flat_map(move |(name, fixes)| {
                    let jumps = traces::with_jumps(&mut rng, &fixes, 20);
                    [(name.clone(), index(&fixes)), (name, index(&jumps))]
                })
        })
    }

    /// Returns the fixes of a node, and checks its summary.
    fn check_node(tree: &Tree, id: NodeId, name: &str) -> Vec<u32> {
        let node = tree.node(id);
        let mut fixes = if node.is_leaf() {
            vec![node.first]
        } else {
            let parts = node.children.map(|child| check_node(tree, child, name));
            parts.concat()
        };
        fixes.sort_unstable();
        assert_eq!(Some(&node.first), fixes.first(), "{name}");
        assert_eq!(Some(&node.last), fixes.last(), "{name}");

        let altitudes = fixes.iter().map(|&i| tree.fixes()[i as usize].altitude());
        assert_eq!(Some(node.lowest), altitudes.clone().min(), "{name}");
        assert_eq!(Some(node.highest), altitudes.max(), "{name}");

        let place = |&i: &u32| {
            let fix = tree.fixes()[i as usize];
            [fix.latitude(), fix.longitude()]
        };
        let is_one_place = fixes.iter().all(|fix| place(fix) == place(&fixes[0]));
        assert_eq!(node.is_one_place, is_one_place, "{name}");
        fixes
    }

    #[test]
    fn nodes_summarize_their_fixes() {
        for (name, tree) in trees() {
            let fixes = check_node(&tree, tree.root(), &name);
            assert!(fixes.into_iter().eq(0..tree.len()), "{name}");
        }
    }

    /// Returns a random node that contains a fix.
    fn node_around(tree: &Tree, rng: &mut Rng, fix: u32) -> NodeId {
        let mut id = tree.root();
        while !tree.node(id).is_leaf() && rng.unit() < 0.8 {
            let node = tree.node(id);
            let leaf = tree.leaf(fix);
            id = node.children[leaf.side(node.level)];
        }
        id
    }

    #[test]
    fn bounds_contain_the_distances() {
        let mut rng = Rng::new(17);
        for (name, mut tree) in trees() {
            for i in 0..500 {
                if i % 100 == 0 {
                    let last = rng.index(tree.len() as usize) as u32;
                    tree.move_center(rng.index(last as usize + 1) as u32, last);
                }
                let fixes = [(); 3].map(|()| rng.index(tree.len() as usize) as u32);
                let ids = fixes.map(|fix| node_around(&tree, &mut rng, fix));
                let nodes = ids.map(|id| tree.node(id));
                let [a, b, c] = nodes;

                let distance = tree.distance(fixes[0], fixes[1]);
                let [shortest, longest] = a.distances(b);
                assert_le!(shortest, distance, "{name}");
                assert_ge!(longest, distance, "{name}");
                assert_ge!(tree.max_distance_by_radius([a, b]), distance, "{name}");

                let legs = [(0, 1), (1, 2), (0, 2)].map(|(i, j)| tree.distance(fixes[i], fixes[j]));
                let perimeter = legs.iter().sum::<f64>();
                let longest_leg = [a.distances(b), b.distances(c), a.distances(c)]
                    .iter()
                    .fold(0., |longest: f64, [_, high]| longest.max(*high));
                let bound = tree.max_perimeter_by_radius(nodes, longest_leg);
                assert_ge!(bound, perimeter, "{name}");
            }
        }
    }

    /// Returns the fixes of all nodes.
    fn node_fixes(tree: &Tree) -> Vec<Vec<u32>> {
        let ids = (0..tree.nodes.len()).map(|id| NodeId(id as u32));
        ids.map(|id| check_node(tree, id, "")).collect()
    }

    /// The search for the [open](super::super::open) routes depends on this.
    #[test]
    fn nodes_keep_their_fixes_in_a_growing_tree() {
        for (name, mut tree) in trees() {
            let before = node_fixes(&tree);
            for fix in tree.fixes.clone().into_iter().rev() {
                tree.push(fix);
                tree.index_next_fix();
            }
            for (old, new) in before.iter().zip(node_fixes(&tree)) {
                assert!(old.iter().all(|fix| new.contains(fix)), "{name}");
            }
        }
    }

    /// The tree contains the older fixes of each place first.
    #[test]
    fn starts_and_finishes_at_one_place() {
        let altitudes = [2000, 1500, 1999, 500, 1000, 501];
        let mut tree = index(&altitudes.map(|altitude| fix(50., 8., altitude)));
        assert_eq!(tree.earliest_start(5), 1);
        assert_eq!(
            [0, 1, 2, 3].map(|start| tree.latest_finish(start)),
            [2, 5, 4, 5]
        );

        for (start, finish) in [(0, 2), (1, 5), (2, 4), (3, 5), (4, 5), (5, 5)] {
            tree.set_last_finish(start, finish);
        }
        tree.update_branches();
        let root = tree.node(tree.root());
        assert_eq!([root.last_finish, root.longest_window], [5, 4]);
    }
}
