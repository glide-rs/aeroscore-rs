//! Additional upper bounds for searches with a ceiling.
//!
//! The upper bound for a [`Span`] uses the longest prefixes without a ceiling.
//! On a long descent, most of them start too high, so their lengths are weak
//! bounds for the valid ones. A [`Row`] comes from a second dynamic program,
//! which excludes most invalid starts. It uses only the *samples* of the row:
//! one fix in each [stride](Row::stride). Its lengths are still upper bounds
//! for the prefixes through all fixes.
//!
//! Only a row that starts at the first fix has a ceiling. Each other row starts
//! at or shortly after the earliest valid start of a finish and accepts all
//! later starts. On a long descent, most of these are low enough.
//!
//! # Why the samples bound all paths
//!
//! Take a path to the end of a search. All its fixes before the end are between
//! the first and the last sample. The proof moves each of these fixes to a
//! sample, but not the end, and compares the lengths:
//!
//! 1. Each fix is in an *interval* between two consecutive samples. Let t be
//!    the fraction of the interval before the fix. Choose one random number
//!    between 0 and 1 for the complete path. *Round* each fix to the later
//!    sample if the number is below its t, and to the earlier sample otherwise.
//!    The order of the fixes stays correct, because all fixes use the same
//!    number.
//! 2. A fix rounds to the later sample with the probability t. Thus the average
//!    of its rounded positions is the point P at the fraction t of the straight
//!    line between the two samples.
//! 3. The length of a leg is at most its [distance bound], which is increasing
//!    and convex in the chord. The chord between two points P is at most the
//!    average chord of the rounded leg. Thus the bound for a leg between two
//!    points P is at most the average of the bounds for the rounded leg. The
//!    same is true for the last leg from P to the end.
//! 4. A fix is usually not exactly at its P. This changes the bound of each
//!    adjacent leg by at most the largest slope of the distance bound
//!    multiplied by the chord from the fix to P. The *charge* of a sample is
//!    the largest such product in the two intervals next to it, so it is
//!    sufficient for each fix that rounds to the sample. A start has one leg
//!    and pays the charge one time. A turnpoint has two legs and pays it two
//!    times. The end is not rounded and pays nothing.
//! 5. Thus the length of the path is at most the average length of the rounded
//!    paths with their charges. For each sample, a row stores the largest
//!    length of a rounded prefix to it with charges. The sum of this length and
//!    the distance bound from the sample to the end covers all rounded paths
//!    with the last turnpoint at the sample. The last turnpoint of the original
//!    path is between two samples. The linear interpolation of their sums at
//!    its t is an upper bound for the path.
//!
//! With stride 1, each fix is a sample, and all charges are zero.
//!
//! For fixes before the first or after the last sample, [`Rows::upper_bound()`]
//! and [`Row::upper_bound()`] add a part of the [track](Trace).
//!
//! [distance bound]: crate::geodesic::max_distance()

use super::trace::Trace;
use super::{BOUND_PADDING, NO_CEILING};
use crate::geodesic::Position;
use crate::path::MAX_LEGS;
use crate::span::Span;

/// The number of stored rows.
///
/// More rows need more memory. With fewer rows, the optimizer calculates a row
/// again more often, for example if the ceiling alternates. The rows of a
/// flight with 54,000 fixes need at most 24 MB.
const MAX_ROWS: usize = 20;

/// On a straight track, rows with stride 1 start at a multiple of this index,
/// so neighboring starts share one row.
const DENSE_ALIGNMENT: usize = 3;

/// On a straight track, rows with a stride above 1 start at a multiple of this
/// index.
///
/// It must be a multiple of all strides.
const SPARSE_ALIGNMENT: usize = 16;

/// The largest difference in meters between track and chord for which a track
/// counts as straight in [`first_sample()`].
const MAX_DETOUR: f64 = 0.02;

/// Rows that start at the first fix round their ceiling up with this mask, so
/// ceilings inside a band of 32 m share one row.
///
/// On a long final glide, each new finish has a slightly lower ceiling. With
/// narrower bands, most finishes then calculate a new row.
const CEILING_MASK: i32 = 31;

/// The length in meters of a prefix with an invalid start.
///
/// The value is so low that the sum with the longest possible path is still
/// negative. An infinite value cannot be interpolated.
const INVALID_START: f64 = -1e9;

/// Limits that decide when the optimizer calculates a row, and with which
/// stride.
///
/// If a suitable row already exists, a search uses it immediately.
pub struct Tuning {
    /// The number of searches for prefixes that one finish needs before the
    /// optimizer calculates a row.
    ///
    /// A finish with fewer searches needs no row.
    pub searches: usize,
    /// The smallest number of fixes between the earliest valid start and the
    /// finish for stride 4.
    pub medium: usize,
    /// The smallest number of fixes between the earliest valid start and the
    /// finish for stride 8.
    pub long: usize,
}

impl Default for Tuning {
    /// These limits keep each row below 8,192 samples for 54,000 fixes.
    fn default() -> Self {
        Self {
            searches: 16,
            medium: 8_192,
            long: 16_384,
        }
    }
}

impl Tuning {
    /// Returns the stride for a number of fixes.
    ///
    /// It must be a power of two. Then each span with at least `stride` fixes
    /// starts at a sample, and the fix after the span is also a sample. A
    /// shorter span is inside one interval.
    fn stride(&self, fixes: usize) -> usize {
        if fixes < self.medium {
            1
        } else if fixes < self.long {
            4
        } else {
            8
        }
    }
}

/// The rows of the latest finishes.
#[derive(Default)]
pub struct Rows {
    pub tuning: Tuning,
    rows: Vec<Row>,
    /// The index of the row for the current finish.
    active: Option<usize>,
}

/// Upper bounds for the prefixes to the samples.
#[derive(Default)]
pub struct Row {
    /// The number of fixes from one sample to the next.
    stride: usize,
    /// The first sample is the fix `first * stride`.
    first: usize,
    ceiling: i32,
    /// The finish of the latest [`Rows::prepare()`] call for this row.
    finish: usize,
    /// The last sample to which a valid start can round.
    last_start: Option<usize>,
    /// The upper bounds in meters at each sample for each number of legs.
    ///
    /// They include the charge of the sample for the next leg.
    lengths: Vec<[f64; MAX_LEGS]>,
    /// The [interpolation errors](Span::interpolation_error()) in meters for
    /// spans of samples, at the index [`Span::middle()`].
    ///
    /// The calculation of the next samples uses them.
    sample_span_errors: Vec<[f64; MAX_LEGS]>,
    /// Upper bounds in meters for the error of a linear interpolation over each
    /// span of fixes, at the index of the sample in the middle.
    ///
    /// Unlike [`Span::interpolation_error()`], it uses one line, from the first
    /// fix of the span to the sample after its last fix. [`Row::upper_bound()`]
    /// uses these errors.
    fix_span_errors: Vec<[f64; MAX_LEGS]>,
    /// The samples before the last sample on the longest paths to it.
    ///
    /// The index is the number of legs before the last one.
    predecessors: [usize; MAX_LEGS - 1],
}

impl Rows {
    pub fn clear(&mut self) {
        self.rows.clear();
        self.active = None;
    }

    /// Returns the strides of all rows with at least one sample.
    #[cfg(test)]
    pub fn strides(&self) -> std::collections::BTreeSet<usize> {
        let rows = self.rows.iter().filter(|row| !row.lengths.is_empty());
        rows.map(|row| row.stride).collect()
    }

    /// Selects the existing row that starts closest to the earliest valid
    /// start.
    ///
    /// [`Self::prepare()`] can later select a better one.
    ///
    /// A row with a higher ceiling permits more starts, so its bounds are also
    /// valid for this ceiling.
    pub fn select(&mut self, earliest_start: usize, ceiling: i32) {
        self.active = (0..self.rows.len())
            .filter(|&i| self.rows[i].ceiling >= ceiling)
            .min_by_key(|&i| self.rows[i].fix(0).abs_diff(earliest_start));
    }

    /// Adds one sample to the row for a finish.
    ///
    /// Returns `true` and adds nothing if the row is already complete.
    ///
    /// This method also selects the row, and creates it if necessary.
    pub fn prepare(
        &mut self,
        trace: &Trace,
        earliest_start: usize,
        finish: usize,
        ceiling: i32,
    ) -> bool {
        let stride = self.tuning.stride(finish - earliest_start);
        let first = first_sample(trace, earliest_start, finish, stride);
        // `Rows::upper_bound()` moves earlier starts to the first sample. Thus
        // a row that does not start at the first fix must accept this sample as
        // a start, also if it is above the ceiling.
        let ceiling = if first == 0 {
            ceiling | CEILING_MASK
        } else {
            NO_CEILING
        };

        let existing = self
            .rows
            .iter()
            .position(|row| row.stride == stride && row.first == first && row.ceiling == ceiling);
        let active = existing.unwrap_or_else(|| {
            let row = Row {
                stride,
                first,
                ceiling,
                ..Row::default()
            };
            self.insert(row)
        });
        self.active = Some(active);

        self.rows[active].prepare(trace, finish)
    }

    /// Adds a row and returns its index.
    ///
    /// If there are already [`MAX_ROWS`] rows, the new one replaces the row
    /// with the earliest finish.
    fn insert(&mut self, mut row: Row) -> usize {
        if self.rows.len() < MAX_ROWS {
            self.rows.push(row);
            return self.rows.len() - 1;
        }
        let oldest = (0..MAX_ROWS)
            .min_by_key(|&i| self.rows[i].finish)
            .unwrap_or(0);
        row.reuse(&mut self.rows[oldest]);
        self.rows[oldest] = row;
        oldest
    }

    /// Returns an upper bound in meters for all paths to the fix `end` with a
    /// valid start, the last turnpoint in the span, and `legs` legs before it.
    ///
    /// No valid start is before `earliest_start`. The result is infinite if
    /// there is no active row, or if it has no bound for the span.
    pub fn upper_bound(
        &self,
        trace: &Trace,
        span: Span,
        legs: usize,
        end: usize,
        earliest_start: usize,
    ) -> f64 {
        let Some(row) = self.active.map(|i| &self.rows[i]) else {
            return f64::INFINITY;
        };
        let first = row.fix(0);
        let goal = trace.position(end);
        if first <= earliest_start {
            return row.upper_bound(trace, span, legs, goal);
        }
        if span.start < first {
            return f64::INFINITY;
        }
        // If all fixes of a path before the first sample move to this sample,
        // the path becomes shorter by at most the track between the earliest
        // valid start and the sample.
        let shift = trace.track(earliest_start, first) + BOUND_PADDING;
        row.upper_bound(trace, span, legs, goal) + shift
    }
}

/// Returns [`Row::first`] for a new row.
///
/// The row starts at or after the earliest valid start. If the track there is
/// almost straight, it starts at a multiple of the alignment, so several starts
/// can share it. With a turn before the first sample, the track that
/// [`Rows::upper_bound()`] adds would make the bounds too weak.
fn first_sample(trace: &Trace, earliest_start: usize, finish: usize, stride: usize) -> usize {
    let alignment = if stride == 1 {
        DENSE_ALIGNMENT
    } else {
        SPARSE_ALIGNMENT
    };
    let aligned = earliest_start.next_multiple_of(alignment);
    // A turn is visible only with three or more fixes.
    let probe = aligned.max(earliest_start + 2);
    let is_straight = probe < finish && {
        let chord = trace.position(earliest_start).chord(trace.position(probe));
        trace.track(earliest_start, probe) <= chord + MAX_DETOUR
    };
    if is_straight {
        aligned / stride
    } else {
        earliest_start.div_ceil(stride)
    }
}

impl Row {
    /// Bounds prefixes from the first fix with a start at or below `ceiling`
    /// meters. Each sample represents an interval of eight fixes.
    pub fn projection(ceiling: i32) -> Self {
        Self {
            stride: 8,
            ceiling,
            ..Self::default()
        }
    }

    /// Adds one sample, or returns `true` if the row already covers the fixes
    /// through the zero-based index `finish`.
    pub fn prepare(&mut self, trace: &Trace, finish: usize) -> bool {
        self.finish = finish;
        // The charge of a sample needs the complete interval after it.
        if self.fix(self.lengths.len() + 1) > finish {
            return true;
        }
        self.push(trace);
        false
    }

    /// Takes the allocations of an old row.
    fn reuse(&mut self, old: &mut Self) {
        for (new, old) in [
            (&mut self.lengths, &mut old.lengths),
            (&mut self.sample_span_errors, &mut old.sample_span_errors),
            (&mut self.fix_span_errors, &mut old.fix_span_errors),
        ] {
            *new = std::mem::take(old);
            new.clear();
        }
    }

    /// Returns the fix index of a sample.
    fn fix(&self, sample: usize) -> usize {
        (self.first + sample) * self.stride
    }

    /// Returns the bound of [`Rows::upper_bound()`] in meters for paths to
    /// `goal` that start at or after the first sample.
    pub fn upper_bound(&self, trace: &Trace, span: Span, legs: usize, goal: Position) -> f64 {
        let stride = self.stride;
        let Some(left) = (span.start / stride).checked_sub(self.first) else {
            return f64::INFINITY;
        };
        let via = |sample: usize| {
            self.lengths[sample][legs] + trace.position(self.fix(sample)).max_distance(goal)
        };

        if span.len > stride {
            let right = left + span.len / stride;
            if right >= self.lengths.len() {
                return f64::INFINITY;
            }
            let error = self.fix_span_errors[(left + right) / 2][legs];
            return via(left).max(via(right)) + error + BOUND_PADDING;
        }

        if left + 1 < self.lengths.len() {
            // The span is between two samples. The bound is linear there, so
            // its maximum is at one end of the span.
            let [from, to] = [via(left), via(left + 1)];
            let fix = if from < to { span.last() } else { span.start };
            let t = (fix - self.fix(left)) as f64 / stride as f64;
            return from + (to - from) * t + BOUND_PADDING;
        }

        // The span does not start before the last sample. If all fixes of the
        // prefix after this sample move back to it, the prefix becomes shorter
        // by at most the track from the sample to the turnpoint. The last leg
        // is at most the track from the turnpoint to the last fix of the span
        // plus the distance from there to the end.
        let Some(lengths) = self.lengths.last() else {
            return f64::INFINITY;
        };
        let last = span.last();
        let track = trace.track(self.fix(self.lengths.len() - 1), last);
        lengths[legs] + track + trace.position(last).max_distance(goal) + BOUND_PADDING
    }

    /// Adds the next sample and calculates its upper bounds.
    fn push(&mut self, trace: &Trace) {
        let sample = self.lengths.len();
        let charge = self.charge(trace, sample);
        let longest = self.longest_with_leg(trace, sample);

        // A leg between two fixes that round to the same sample has no length.
        let mut lengths = [charge; MAX_LEGS];
        for legs in 1..MAX_LEGS {
            lengths[legs] = longest[legs - 1].max(lengths[legs - 1]) + 2. * charge;
        }
        // If all fixes near the sample are above the ceiling, no valid start
        // rounds to it. The higher numbers of legs keep the paths that start
        // here, which only makes the bounds weaker.
        let fix = self.fix(sample);
        let mut neighbors = fix.saturating_sub(self.stride)..=fix + self.stride;
        if neighbors.all(|i| trace.altitude(i) > self.ceiling) {
            lengths[0] = INVALID_START;
        } else {
            self.last_start = Some(sample);
        }
        self.lengths.push(lengths);
        self.sample_span_errors.push([0.; MAX_LEGS]);
        self.fix_span_errors.push([0.; MAX_LEGS]);

        self.update_sample_span_errors(trace, sample);
        self.update_fix_span_errors(trace, sample);
    }

    /// Returns the charge of a sample in meters.
    ///
    /// See the [module documentation](self).
    fn charge(&self, trace: &Trace, sample: usize) -> f64 {
        let fix = self.fix(sample);
        [fix.saturating_sub(self.stride), fix]
            .into_iter()
            .flat_map(|left| (left + 1..left + self.stride).map(move |i| (left, i)))
            .map(|(left, i)| deviation(trace, left, left + self.stride, i))
            .fold(0., f64::max)
    }

    /// Returns the lengths in meters of the longest paths to a new sample from
    /// earlier samples, without the charge of the new sample.
    ///
    /// The index is the number of legs before the last one.
    fn longest_with_leg(&mut self, trace: &Trace, sample: usize) -> [f64; MAX_LEGS - 1] {
        let end = self.fix(sample);
        let mut longest = [0.; MAX_LEGS - 1];
        let mut predecessors = self.predecessors;
        if sample > 0 {
            // The predecessors of the previous sample are often good ones.
            for (legs, &i) in predecessors.iter().enumerate() {
                longest[legs] = self.lengths[i][legs] + trace.max_distance(self.fix(i), end);
            }
        }
        for span in Span::cover(sample) {
            self.improve_predecessors(trace, span, end, &mut longest, &mut predecessors);
        }
        self.predecessors = predecessors;
        longest
    }

    /// Looks for better predecessors in a span of samples.
    fn improve_predecessors(
        &self,
        trace: &Trace,
        span: Span,
        end: usize,
        longest: &mut [f64; MAX_LEGS - 1],
        predecessors: &mut [usize; MAX_LEGS - 1],
    ) {
        if span.len <= 4 {
            for i in span.start..=span.last() {
                let distance = trace.max_distance(self.fix(i), end);
                for legs in 0..MAX_LEGS - 1 {
                    let length = self.lengths[i][legs] + distance;
                    if length > longest[legs] {
                        longest[legs] = length;
                        predecessors[legs] = i;
                    }
                }
            }
            return;
        }
        let errors = &self.sample_span_errors[span.middle()];
        let can_improve = span.ends().into_iter().any(|i| {
            let lengths = self.interpolation_lengths(i);
            let distance = trace.max_distance(self.fix(i), end);
            (0..MAX_LEGS - 1).any(|k| lengths[k] + distance + errors[k] > longest[k])
        });
        if can_improve {
            for half in span.halves() {
                self.improve_predecessors(trace, half, end, longest, predecessors);
            }
        }
    }

    /// Interpolating between [`INVALID_START`] and a valid start can give an
    /// error of nearly a billion meters. Raising the invalid length to zero
    /// still gives an upper bound. Single samples keep the invalid length.
    fn interpolation_lengths(&self, sample: usize) -> [f64; MAX_LEGS] {
        let mut lengths = self.lengths[sample];
        lengths[0] = lengths[0].max(0.);
        lengths
    }

    /// Calculates [`Self::sample_span_errors`] for the spans of samples that
    /// end at a new sample.
    fn update_sample_span_errors(&mut self, trace: &Trace, sample: usize) {
        for span in Span::containing(sample, sample + 1) {
            let mut errors = span.interpolation_error(
                trace.slope(),
                |i| trace.position(self.fix(i)),
                |i| self.interpolation_lengths(i),
                |half| self.sample_span_errors[half.middle()],
            );
            // A span without a start can only improve paths with a turnpoint.
            if self.last_start.is_none_or(|i| i < span.start) {
                errors[0] = f64::NEG_INFINITY;
            }
            self.sample_span_errors[span.middle()] = errors;
        }
    }

    /// Calculates [`Self::fix_span_errors`] for the spans of fixes that end
    /// directly before a new sample.
    ///
    /// The line over such a span goes from the sample at its first fix to the
    /// new sample. The lines over its halves meet at the sample in the middle.
    /// The difference between the line over a half and the line over the span
    /// is zero at the outer end of the half and changes linearly to the middle.
    /// Thus only the middle can increase the error.
    fn update_fix_span_errors(&mut self, trace: &Trace, sample: usize) {
        let mut len = 2;
        while len <= sample && (self.first + sample).is_multiple_of(len) {
            let left = sample - len;
            let middle = sample - len / 2;
            let deviation = deviation(trace, self.fix(left), self.fix(sample), self.fix(middle));
            for legs in 0..MAX_LEGS {
                let half_error = if len == 2 {
                    0.
                } else {
                    let [a, b] = [middle - len / 4, middle + len / 4];
                    self.fix_span_errors[a][legs].max(self.fix_span_errors[b][legs])
                };
                let [from, to, length] = [left, sample, middle].map(|i| self.lengths[i][legs]);
                let error = length - (from + to) * 0.5 + deviation;
                self.fix_span_errors[middle][legs] = half_error + error.max(0.);
            }
            len *= 2;
        }
    }
}

/// Returns the largest possible change of a distance bound in meters if a fix
/// moves to the linear interpolation between two others.
fn deviation(trace: &Trace, left: usize, right: usize, fix: usize) -> f64 {
    let t = (fix - left) as f64 / (right - left) as f64;
    let line = trace.position(left).interpolate(trace.position(right), t);
    trace.slope() * trace.position(fix).chord(line)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::free::{FreeDistance, tables::sparse::Sparse};
    use crate::testing::{Rng, fix, traces};
    use crate::{Fix, RouteSet};
    use claims::{assert_ge, assert_le};

    #[test]
    fn starts_inside_a_span_with_invalid_ends() {
        let mut trace = Trace::new();
        for i in 0..66 {
            let altitude = if i == 0 || i == 21 { 500 } else { 2000 };
            let longitude = match i {
                8 => 10.,
                21 => 9.,
                _ => 8.,
            };
            trace.push(fix(50., longitude, altitude));
        }
        let mut row = Row {
            stride: 1,
            ceiling: 1000,
            ..Row::default()
        };
        for end in 0..65 {
            row.push(&trace);
            let longest = (0..end)
                .filter(|&i| i <= 1 || (20..=22).contains(&i))
                .map(|i| trace.max_distance(i, end))
                .fold(0., f64::max);
            assert_eq!(row.lengths[end][1], longest, "sample {end}");
        }
    }

    /// Returns the lengths in meters of the longest prefixes with a valid start
    /// to each fix.
    ///
    /// The inner index is the number of legs.
    fn longest_prefixes(trace: &Trace, ceiling: i32) -> Vec<[f64; MAX_LEGS]> {
        let mut longest: Vec<[f64; MAX_LEGS]> = Vec::new();
        for end in 0..trace.len() {
            let mut lengths = [f64::NEG_INFINITY; MAX_LEGS];
            if trace.altitude(end) <= ceiling {
                lengths = [0.; MAX_LEGS];
            }
            for (i, previous) in longest.iter().enumerate() {
                let distance = trace.distance(i, end);
                for legs in 1..MAX_LEGS {
                    lengths[legs] = lengths[legs].max(previous[legs - 1] + distance);
                }
            }
            longest.push(lengths);
        }
        longest
    }

    #[test]
    fn sparse_prefixes_match_the_longest_valid_paths() {
        let ceiling = 1500;
        for (name, mut fixes) in traces::scenarios(3, 70) {
            let first = fixes[0];
            fixes[0] = fix(first.latitude(), first.longitude(), ceiling);
            let mut free = FreeDistance::new(RouteSet::FREE_5_TURNPOINTS);
            for fix in fixes {
                free.push(fix);
            }
            while !free.is_final() {
                free.step();
            }
            let mut table = Sparse::new(ceiling);
            let longest = longest_prefixes(&free.trace, ceiling);
            for (end, lengths) in longest.iter().enumerate() {
                while !table.row.prepare(&free.trace, end) {}
                for (legs, &length) in lengths.iter().enumerate().skip(1) {
                    let mut budget = usize::MAX;
                    let path = table.path(&mut free, end, legs, 0., &mut budget).unwrap();
                    assert_le!(free.trace.altitude(path.start()), ceiling, "{name}");
                    assert!(path.fixes(legs).is_sorted(), "{name}");
                    assert_eq!(path.fixes(legs).last(), Some(end), "{name}");
                    assert_le!((path.length - length).abs(), 0.001 * legs as f64, "{name}");
                }
            }
        }
    }

    /// Checks that no path with a valid start exceeds the bounds of the spans
    /// before the finish.
    fn assert_bounds(
        rows: &Rows,
        trace: &Trace,
        longest: &[[f64; MAX_LEGS]],
        finish: usize,
        earliest_start: usize,
    ) {
        let turnpoints = longest.iter().enumerate().take(finish);
        for (turnpoint, prefixes) in turnpoints.skip(earliest_start) {
            let fix = Span {
                start: turnpoint,
                len: 1,
            };
            for span in std::iter::once(fix).chain(Span::containing(turnpoint, finish)) {
                for (legs, prefix) in prefixes.iter().enumerate().skip(1) {
                    let length = prefix + trace.distance(turnpoint, finish);
                    let bound = rows.upper_bound(trace, span, legs, finish, earliest_start);
                    assert_ge!(bound, length, "fix {turnpoint}, {legs} legs, {}", span.len);
                }
            }
        }
    }

    /// Checks the bounds for several finishes, before and after the calculation
    /// of their row.
    fn check(rng: &mut Rng, fixes: &[Fix]) {
        let mut trace = Trace::new();
        for &fix in fixes {
            trace.push(fix);
        }
        for [medium, long] in [[0, 0], [0, 70], [70, 70]] {
            let mut rows = Rows {
                tuning: Tuning {
                    searches: 0,
                    medium,
                    long,
                },
                ..Rows::default()
            };
            for _ in 0..6 {
                let finish = 1 + rng.index(trace.len() - 1);
                let ceiling = trace.altitude(rng.index(finish));
                let earliest_start = trace.first_valid_start(ceiling);
                let longest = longest_prefixes(&trace, ceiling);

                rows.select(earliest_start, ceiling);
                assert_bounds(&rows, &trace, &longest, finish, earliest_start);
                while !rows.prepare(&trace, earliest_start, finish, ceiling) {}
                assert_bounds(&rows, &trace, &longest, finish, earliest_start);
            }
        }
    }

    #[test]
    fn bounds_cover_all_prefixes() {
        for seed in 0..15 {
            let mut rng = Rng::new(seed);
            for (_, fixes) in traces::scenarios(seed, 70) {
                check(&mut rng, &fixes);
            }
        }
    }

    #[test]
    fn bounds_cover_jumps_over_the_whole_globe() {
        for seed in 0..15 {
            let mut rng = Rng::new(seed);
            for (_, fixes) in traces::scenarios(seed, 70) {
                let interval = 2 + rng.index(70);
                let fixes = traces::with_jumps(&mut rng, &fixes, interval);
                check(&mut rng, &fixes);
            }
        }
    }
}
