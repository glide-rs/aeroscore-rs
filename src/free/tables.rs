//! The longest valid prefixes for a few fixed ceilings.
//!
//! The search for real routes finds valid prefixes only for single finishes, and
//! only if it needs them. A caller that needs them for the same ceilings again
//! after each new fix can store them in a [`Table`].
//!
//! Each table has one ceiling. A [sparse] table finds valid prefixes on demand.
//! A complete table stores the longest valid prefix lengths for each fix.
//! Both depend only on the recorded fixes, so a new fix leaves all entries
//! valid. The bounds below apply to the complete table.
//!
//! # Accuracy
//!
//! A leg shorter than [`SHORT_LEG`] uses the [distance bound], which is at most
//! 0.081 m too large. All other legs have their exact length. With k legs, a
//! stored length is thus at most `0.081 k` meters longer than its path.
//!
//! The search for an entry ignores gains of at most [`TABLE_TOLERANCE`] for each
//! leg, and the stored length is rounded down to a multiple of [`LENGTH_UNIT`].
//! The stored length is thus at most `0.092 k` meters shorter than the longest
//! valid prefix.
//!
//! [distance bound]: crate::geodesic::max_distance()

pub mod sparse;

use super::{BOUND_PADDING, FreeDistance, PREFIX_LEGS, TRACK_PADDING, Trace};
use crate::RouteSet;
use crate::path::{MAX_LEGS, Path};
use crate::span::Span;
use sparse::Sparse;

/// The number of stored tables.
///
/// One projection of a recorded flight needs at most 10 tables, but the levels
/// change when the glider climbs or descends. With fewer tables, the optimizer
/// calculates a table again more often. The tables of a flight with 54,000 fixes
/// need at most 35 MB.
const MAX_TABLES: usize = 24;

/// The possible gain in meters that the search for an entry ignores for each
/// leg.
const TABLE_TOLERANCE: f64 = 0.06;

/// The length in meters below which a leg uses the distance bound.
const SHORT_LEG: f64 = 118_000.;

/// The unit of the stored lengths in meters.
///
/// Five legs around the globe have fewer than 2^32 units.
const LENGTH_UNIT: f64 = 1. / 32.;

/// The number of fixes in a [`Block`].
///
/// It must be a power of two.
const BLOCK_LEN: usize = 256;

/// The tables of the latest ceilings.
#[derive(Default)]
pub struct Tables {
    tables: Vec<Table>,
    /// The number of calls of [`Self::prepare()`].
    calls: usize,
}

impl Tables {
    pub fn clear(&mut self) {
        self.tables.clear();
    }

    /// Returns the table for a ceiling, and creates it if necessary.
    ///
    /// `earliest_start` is the first fix that is not above the ceiling. If there
    /// are already [`MAX_TABLES`] tables, a new one replaces the table that was
    /// not used for the longest time.
    pub fn prepare(&mut self, ceiling: i32, earliest_start: usize) -> &mut Table {
        self.calls += 1;
        let mut tables = self.tables.iter();
        let index = tables
            .position(|table| table.ceiling == ceiling)
            .unwrap_or_else(|| {
                if self.tables.len() == MAX_TABLES {
                    let last_uses = self.tables.iter().map(|table| table.last_use).enumerate();
                    let oldest = last_uses.min_by_key(|&(_, last_use)| last_use);
                    self.tables.swap_remove(oldest.map_or(0, |(i, _)| i));
                }
                self.tables.push(Table::new(ceiling, earliest_start));
                self.tables.len() - 1
            });
        let table = &mut self.tables[index];
        table.last_use = self.calls;
        table
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.tables.len()
    }
}

/// The lengths of the longest prefixes with a valid start for one ceiling.
///
/// The *entry* i belongs to the fix `first + i`. No fix before `first` is a
/// valid start.
pub struct Table {
    /// The first complete entry replaces the sparse table for this ceiling.
    sparse: Option<Box<Sparse>>,
    ceiling: i32,
    first: usize,
    len: usize,
    /// Blocks with a fixed size keep their place when the table grows. A single
    /// list would need two copies for a moment.
    blocks: Vec<Box<Block>>,
    /// The last turnpoints of the latest entry that was searched.
    ///
    /// The index is the number of legs before the last one.
    predecessors: [usize; PREFIX_LEGS],
    /// The number of the latest [`Tables::prepare()`] call for this table.
    last_use: usize,
}

struct Block {
    /// The lengths for one to [`PREFIX_LEGS`] legs in units of [`LENGTH_UNIT`].
    lengths: [[u32; PREFIX_LEGS]; BLOCK_LEN],
    /// The summaries of the spans with more than four entries.
    ///
    /// The middle of such a span is a multiple of 4, so the index is a quarter
    /// of [`Span::middle()`].
    summaries: [Summary; BLOCK_LEN / 4],
}

/// The properties of all entries in a span that a bound needs.
#[derive(Clone, Copy, Default)]
struct Summary {
    /// The lowest altitude in meters.
    lowest: i32,
    /// The [interpolation errors](Span::interpolation_error()) in meters.
    ///
    /// The index is the number of legs.
    error: [f32; MAX_LEGS],
}

/// The best last legs of the prefixes to one fix.
///
/// The index is the number of legs before the last one.
#[derive(Default)]
struct LastLegs {
    lengths: [f64; PREFIX_LEGS],
    predecessors: [usize; PREFIX_LEGS],
}

impl LastLegs {
    fn offer(&mut self, legs: usize, predecessor: usize, length: f64) {
        if length > self.lengths[legs] {
            self.lengths[legs] = length;
            self.predecessors[legs] = predecessor;
        }
    }
}

impl Table {
    fn new(ceiling: i32, first: usize) -> Self {
        Self {
            sparse: None,
            ceiling,
            first,
            len: 0,
            blocks: Vec::new(),
            predecessors: [0; PREFIX_LEGS],
            last_use: 0,
        }
    }

    /// Returns the sparse table if a search can still use it.
    ///
    /// The first fix must be a valid start. Short flights can afford the
    /// complete table. The upper limit keeps a row within 8,192 samples.
    pub fn sparse(&mut self, fixes: usize) -> Option<&mut Sparse> {
        if self.len > 0 || self.first != 0 || !(16_384..=65_536).contains(&fixes) {
            return None;
        }
        let new = || Box::new(Sparse::new(self.ceiling));
        Some(self.sparse.get_or_insert_with(new))
    }

    /// Returns the fix index of an entry.
    pub fn fix(&self, entry: usize) -> usize {
        self.first + entry
    }

    pub fn len(&self) -> usize {
        self.len
    }

    /// Returns the stored length in meters of the longest prefix to an entry.
    pub fn length(&self, entry: usize, legs: usize) -> f64 {
        if legs == 0 {
            return 0.;
        }
        let units = self.blocks[entry / BLOCK_LEN].lengths[entry % BLOCK_LEN][legs - 1];
        f64::from(units) * LENGTH_UNIT
    }

    /// Returns the interpolation error in meters for a span with more than four
    /// entries.
    pub fn interpolation_error(&self, span: Span, legs: usize) -> f64 {
        f64::from(self.summary(span).error[legs])
    }

    fn summary(&self, span: Span) -> &Summary {
        let middle = span.middle();
        &self.blocks[middle / BLOCK_LEN].summaries[middle % BLOCK_LEN / 4]
    }

    /// Adds the entry for the next fix.
    ///
    /// The fix must have complete prefixes in `free`. `slope` must be a limit
    /// for the slope of the distance bound, and it must be the same for all
    /// entries.
    pub fn push(&mut self, free: &mut FreeDistance, slope: f64) {
        let entry = self.len;
        if entry == 0 {
            self.sparse = None;
        }
        let lengths = if free.selected.contains(RouteSet::FREE_5_TURNPOINTS) {
            self.longest_lengths(free, entry, [0, 1, 2, 3, 4])
        } else {
            self.longest_lengths(free, entry, [0, 1, 2])
        };

        if entry.is_multiple_of(BLOCK_LEN) {
            self.blocks.push(Box::new(Block {
                lengths: [[0; PREFIX_LEGS]; BLOCK_LEN],
                summaries: [Summary::default(); BLOCK_LEN / 4],
            }));
        }
        let block = &mut self.blocks[entry / BLOCK_LEN];
        block.lengths[entry % BLOCK_LEN] = lengths.map(|length| (length / LENGTH_UNIT) as u32);
        self.len += 1;

        for span in Span::containing(entry, self.len).filter(|span| span.len > 4) {
            let summary = self.summarize(&free.trace, span, slope);
            let middle = span.middle();
            self.blocks[middle / BLOCK_LEN].summaries[middle % BLOCK_LEN / 4] = summary;
        }
    }

    /// Returns the lengths in meters for a new entry.
    fn longest_lengths<const N: usize>(
        &mut self,
        free: &mut FreeDistance,
        entry: usize,
        legs: [usize; N],
    ) -> [f64; PREFIX_LEGS] {
        let end = self.fix(entry);
        // If the longest paths without a ceiling are valid, no other valid path
        // is longer.
        let mut paths = legs.into_iter().map(|k| free.path(end, k + 1));
        if paths.all(|path| free.is_valid(&path, self.ceiling)) {
            let mut lengths = [0.; PREFIX_LEGS];
            for k in legs {
                lengths[k] = free.path_length(end, k + 1);
            }
            return lengths;
        }

        let direct = self.leg(&mut free.trace, 0, end);
        let mut best = LastLegs {
            lengths: [direct; PREFIX_LEGS],
            ..LastLegs::default()
        };
        // No prefix is longer than the track from the earliest valid start.
        let track = free.trace.track(self.first, end) + TRACK_PADDING;
        if track <= direct + TABLE_TOLERANCE {
            return best.lengths;
        }
        // The predecessors of the previous entry are often good ones.
        for k in legs {
            let predecessor = self.predecessors[k];
            let length = self.length(predecessor, k) + self.leg(&mut free.trace, predecessor, end);
            best.offer(k, predecessor, length);
        }
        for span in Span::cover(entry) {
            self.improve(&mut free.trace, span, end, legs, TABLE_TOLERANCE, &mut best);
        }
        self.predecessors = best.predecessors;
        best.lengths
    }

    /// Looks for better last turnpoints in a span of entries.
    ///
    /// A fixed number of prefix lengths lets the compiler unroll the inner
    /// loops for both table construction and path reconstruction.
    ///
    /// Ignores gains of at most `tolerance` meters.
    fn improve<const N: usize>(
        &self,
        trace: &mut Trace,
        span: Span,
        end: usize,
        legs: [usize; N],
        tolerance: f64,
        best: &mut LastLegs,
    ) {
        span.visit(|span| {
            if span.len > 4 {
                let summary = self.summary(span);
                let can_start = summary.lowest <= self.ceiling;
                return span.ends().into_iter().any(|i| {
                    let distance = trace.max_distance(self.fix(i), end) + BOUND_PADDING;
                    legs.into_iter().any(|k| {
                        let bound = self.length(i, k) + distance + f64::from(summary.error[k]);
                        (k > 0 || can_start) && bound > best.lengths[k] + tolerance
                    })
                });
            }
            for i in span.start..=span.last() {
                let bound = trace.max_distance(self.fix(i), end);
                let can_start = trace.altitude(self.fix(i)) <= self.ceiling;
                let mut leg = None;
                for k in legs {
                    let length = self.length(i, k);
                    if (k > 0 || can_start) && length + bound > best.lengths[k] + tolerance {
                        let leg = *leg.get_or_insert_with(|| self.leg(trace, i, end));
                        best.offer(k, i, length + leg);
                    }
                }
            }
            false
        });
    }

    /// Returns the length in meters of a leg from an entry to a fix.
    fn leg(&self, trace: &mut Trace, entry: usize, end: usize) -> f64 {
        let bound = trace.max_distance(self.fix(entry), end);
        if bound < SHORT_LEG {
            bound
        } else {
            trace.cached_distance(self.fix(entry), end)
        }
    }

    fn summarize(&self, trace: &Trace, span: Span, slope: f64) -> Summary {
        let [left, right] = span.halves().map(|half| {
            if half.len > 4 {
                return self.summary(half).lowest;
            }
            let altitudes = (half.start..=half.last()).map(|i| trace.altitude(self.fix(i)));
            altitudes.fold(i32::MAX, i32::min)
        });
        let error = span.interpolation_error(
            slope,
            |i| trace.position(self.fix(i)),
            |i| std::array::from_fn(|legs| self.length(i, legs)),
            |half| self.summary(half).error.map(f64::from),
        );
        Summary {
            lowest: left.min(right),
            error: error.map(|error| (error as f32).next_up()),
        }
    }

    /// Returns the path that belongs to a stored length, with its exact length.
    ///
    /// The table does not store the turnpoints, because only few paths become a
    /// part of a route. This function searches for them again.
    pub fn path(&self, free: &mut FreeDistance, entry: usize, legs: usize) -> Path {
        let end = self.fix(entry);
        if legs == 0 {
            return Path::at(end);
        }
        let stored = self.length(entry, legs);
        let path = free.path(end, legs);
        if free.is_valid(&path, self.ceiling) && path.length >= stored {
            return path;
        }

        let k = legs - 1;
        let mut best = LastLegs::default();
        best.lengths[k] = self.leg(&mut free.trace, 0, end);
        if best.lengths[k] < stored {
            // The stored length is rounded down, so only its path and longer
            // ones can exceed this value.
            best.lengths[k] = stored - LENGTH_UNIT;
            for span in Span::cover(entry) {
                self.improve(&mut free.trace, span, end, [k], 0., &mut best);
            }
        }
        let predecessor = best.predecessors[k];
        let distance = free.trace.cached_distance(self.fix(predecessor), end);
        self.path(free, predecessor, k).extend(k, end, distance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::free::Turnpoints;
    use crate::testing::{Rng, traces};
    use crate::{Fix, rules};
    use claims::{assert_ge, assert_le};

    /// Returns a search with complete prefixes for all fixes.
    fn solve(fixes: &[Fix]) -> FreeDistance {
        let mut free = FreeDistance::new(RouteSet::ALL);
        for &fix in fixes {
            free.push(fix);
        }
        while !free.is_final() {
            free.step();
        }
        free
    }

    /// Compares a table with the real routes to finishes that permit the same
    /// starts.
    ///
    /// The finish is at the place of the last fix of a part of the flight, so
    /// the real search gives the longest valid path to this fix.
    fn check(name: &str, fixes: &[Fix], ceiling: i32) {
        let mut free = solve(fixes);
        let first = free.trace.first_valid_start(ceiling);
        if first == fixes.len() {
            return;
        }
        let mut tables = Tables::default();
        let table = tables.prepare(ceiling, first);
        for end in first..fixes.len() {
            let slope = free.trace.slope();
            table.push(&mut free, slope);
            for legs in 1..=PREFIX_LEGS {
                let path = table.path(&mut free, end - first, legs);
                assert_le!(free.trace.altitude(path.start()), ceiling, "{name}");
                assert!(path.fixes(legs).is_sorted(), "{name}");
                assert_eq!(path.fixes(legs).last(), Some(end), "{name}");

                let points: Vec<_> = path.fixes(legs).collect();
                let pairs = points.windows(2);
                let length: f64 = pairs.map(|leg| free.trace.distance(leg[0], leg[1])).sum();
                assert_le!((path.length - length).abs(), 1e-6, "{name}");

                let stored = table.length(end - first, legs);
                assert_le!(stored, length + 0.081 * legs as f64, "{name}");
                assert_ge!(stored, length - 0.092 * legs as f64, "{name}");
            }
        }

        // One more fix at the end has the ceiling of the table.
        let last = fixes[fixes.len() - 1];
        let altitude = ceiling - rules::max_start_altitude(0);
        let finish = crate::testing::fix(last.latitude(), last.longitude(), altitude);
        let extended = solve(&[fixes, &[finish]].concat());
        let (real, _) = solve(fixes).longest(Turnpoints::Three);
        let (expected, _) = extended.longest(Turnpoints::Three);
        let length = table.length(fixes.len() - 1 - first, 4).max(real);
        assert_ge!(length, expected - 0.092 * 4., "{name}");
    }

    #[test]
    fn tables_of_generated_flights() {
        for seed in 0..10 {
            let mut rng = Rng::new(seed);
            for (name, fixes) in traces::scenarios(seed, 70) {
                let ceiling = fixes[rng.index(fixes.len())].altitude();
                check(&name, &fixes, ceiling);
                let fixes = traces::with_jumps(&mut rng, &fixes, 20);
                check(&name, &fixes, ceiling);
            }
        }
    }

    #[test]
    fn spans_over_several_blocks() {
        let (name, fixes) = traces::scenarios(1, 3 * BLOCK_LEN).swap_remove(1);
        for ceiling in [1500, 2500, 3500] {
            check(&name, &fixes, ceiling);
        }
    }

    #[test]
    fn new_table_replaces_the_oldest_one() {
        let mut tables = Tables::default();
        for ceiling in 0..MAX_TABLES as i32 {
            tables.prepare(ceiling, 0);
        }
        tables.prepare(0, 0);
        tables.prepare(-1, 0);
        assert_eq!(tables.len(), MAX_TABLES);
        let ceilings: Vec<_> = tables.tables.iter().map(|table| table.ceiling).collect();
        assert!(ceilings.contains(&0));
        assert!(!ceilings.contains(&1));
    }
}
