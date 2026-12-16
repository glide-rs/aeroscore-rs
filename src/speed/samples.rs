//! Upper bounds for prefixes from a few samples of the track.
//!
//! The bounds come from a dynamic program that uses only one *sample* in each
//! [`STRIDE`] of fixes. It does not know the ceiling, so it accepts all starts
//! from the first sample on.
//!
//! The proof is the same as for the rows in `src/free/rows.rs`. Each fix of a
//! path can be *rounded* to the sample before it or after it. If each sample
//! adds a *charge* for the deviation of the track from a straight line, a path
//! is not longer than the average of its rounded paths.
//!
//! The first sample is at a multiple of [`ALIGNMENT`], so many finishes share
//! the same samples. Fixes before the first sample move to it. This shortens a
//! path by at most the track between them. Fixes after the last sample move
//! back to it in the same way.

use super::PREFIX_LEGS;
use super::trace::Trace;
use crate::geodesic::Position;

/// The number of fixes from one sample to the next.
const STRIDE: usize = 16;

/// The first sample is at a multiple of this index.
///
/// It must be a multiple of [`STRIDE`].
const ALIGNMENT: usize = 128;

/// The length in meters that covers the rounding errors of an upper bound.
const BOUND_PADDING: f64 = 0.000_1;

/// The samples for the window of the current finish.
#[derive(Default)]
pub struct Samples {
    /// The index of the fix at the first sample.
    first: usize,
    samples: Vec<Sample>,
    /// Bounds for one to `PREFIX_LEGS` legs at each fix between the first
    /// sample (inclusive) and the last one (exclusive).
    interpolated: Vec<[f64; PREFIX_LEGS]>,
    /// The length of the track in meters from the earliest start to the
    /// first sample. This can change even when the samples stay the same.
    leading_track: f64,
}

struct Sample {
    position: Position,
    /// The largest deviation in meters of the fixes between this sample and the
    /// next one from the line between both.
    deviation: f64,
    /// The upper bounds in meters for the rounded paths to this sample, with
    /// its charge.
    ///
    /// The index is the number of legs.
    lengths: [f64; PREFIX_LEGS + 1],
}

impl Samples {
    pub fn clear(&mut self) {
        self.samples.clear();
        self.interpolated.clear();
    }

    /// Adds one sample for a finish and its earliest valid start.
    ///
    /// Returns `true` and adds nothing if there are already enough samples.
    pub fn prepare(&mut self, trace: &Trace, start: usize, finish: usize) -> bool {
        let first = start.next_multiple_of(ALIGNMENT);
        if first != self.first {
            self.first = first;
            self.clear();
        }
        // The charge of a sample needs the complete stride after it.
        let fix = first + self.samples.len() * STRIDE;
        let next = fix + STRIDE;
        if next > finish {
            if !self.samples.is_empty() {
                self.leading_track = trace.track(start, first);
            }
            return true;
        }

        let position = trace.position(fix);
        let deviation = (fix + 1..next)
            .map(|i| trace.deviation_from_line(fix, next, i))
            .fold(0., f64::max);
        let deviation_before = self.samples.last().map_or(0., |sample| sample.deviation);
        let charge = trace.slope() * deviation.max(deviation_before);

        // A start has one leg and pays the charge one time. All other fixes
        // pay it two times. A leg between two fixes that round to the same
        // sample has no length.
        let mut lengths = [0f64; PREFIX_LEGS + 1];
        for sample in &self.samples {
            let distance = sample.position.max_distance(position);
            for legs in 1..=PREFIX_LEGS {
                lengths[legs] = lengths[legs].max(sample.lengths[legs - 1] + distance);
            }
        }
        lengths[0] = charge;
        for legs in 1..=PREFIX_LEGS {
            lengths[legs] = lengths[legs].max(lengths[legs - 1]) + 2. * charge;
        }
        if let Some(left) = self.samples.last() {
            for i in 0..STRIDE {
                let bounds = std::array::from_fn(|k| {
                    let from = left.lengths[k + 1];
                    from + (lengths[k + 1] - from) * i as f64 / STRIDE as f64
                });
                self.interpolated.push(bounds);
            }
        }
        self.samples.push(Sample {
            position,
            deviation,
            lengths,
        });
        false
    }

    /// Returns an upper bound in meters for all prefixes with `legs` legs from
    /// the earliest start or a later fix to `fix`.
    ///
    /// The result is infinite if there is no sample at or before `fix`.
    pub fn upper_bound(&self, trace: &Trace, fix: usize, legs: usize) -> f64 {
        let (Some(last), Some(offset)) = (self.samples.last(), fix.checked_sub(self.first)) else {
            return f64::INFINITY;
        };
        let length = if let Some(bounds) = self.interpolated.get(offset) {
            bounds[legs - 1]
        } else {
            let last_fix = self.first + (self.samples.len() - 1) * STRIDE;
            last.lengths[legs] + trace.track(last_fix, fix)
        };
        self.leading_track + length + BOUND_PADDING
    }
}
