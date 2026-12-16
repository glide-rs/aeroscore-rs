use crate::Fix;
use crate::geodesic::{Ellipsoid, FAR_SLOPE, NEAR_LIMIT, NEAR_SLOPE, Position};
use crate::path::Path;
use crate::span::Span;

/// The longest distance bound in meters that [`Trace::estimate()`] uses.
///
/// The bound is then at most 5 cm too long, see
/// [`max_excess()`](crate::geodesic::max_excess).
const MAX_ESTIMATE: f64 = 100_000.;

/// The length in meters that covers the rounding error of one geodesic
/// calculation.
const DISTANCE_PADDING: f64 = 0.000_000_1;

/// The fixes of a flight, and values that depend only on them.
///
/// The *track* connects the recorded fixes in order. The track between two
/// fixes is at least as long as each path between them.
pub struct Trace {
    ellipsoid: Ellipsoid,
    fixes: Vec<Fix>,
    positions: Vec<Position>,
    /// An upper bound in meters for the length of the track from the first fix
    /// to each fix.
    track: Vec<f64>,
    /// The summary of each span with at least two fixes, at the index
    /// [`Span::middle()`].
    summaries: Vec<Summary>,
    slope: f64,
    /// The start, end, and exact length in meters of recently used legs.
    distances: Vec<(usize, usize, f64)>,
}

/// The properties of all fixes in a span.
#[derive(Clone, Copy, Default)]
struct Summary {
    /// The lowest altitude in meters.
    lowest: i32,
    /// The [deviation](Trace::deviation()) in meters.
    deviation: f64,
}

impl Trace {
    pub fn new() -> Self {
        Self {
            ellipsoid: Ellipsoid::wgs84(),
            fixes: Vec::new(),
            positions: Vec::new(),
            track: Vec::new(),
            summaries: Vec::new(),
            slope: NEAR_SLOPE,
            distances: Vec::new(),
        }
    }

    pub fn push(&mut self, fix: Fix) {
        let position = Position::from(&fix);
        let first = self.positions.first().unwrap_or(&position);
        if position.chord(*first) > NEAR_LIMIT {
            self.slope = FAR_SLOPE;
        }

        // After many GPS jumps, the rounding error of the sum can be larger
        // than a short step. The difference between two sums must still be an
        // upper bound.
        let track = match (self.fixes.last(), self.track.last()) {
            (Some(previous), Some(track)) => {
                let step = self.ellipsoid.distance(previous, &fix) + DISTANCE_PADDING;
                (track + step).next_up()
            }
            _ => 0.,
        };

        self.fixes.push(fix);
        self.positions.push(position);
        self.track.push(track);
        self.summaries.push(Summary::default());
        let index = self.len() - 1;
        for span in Span::containing(index, self.len()) {
            self.summaries[span.middle()] = self.summarize(span);
        }
    }

    pub fn fixes(&self) -> &[Fix] {
        &self.fixes
    }

    pub fn len(&self) -> usize {
        self.fixes.len()
    }

    pub fn time(&self, fix: usize) -> i32 {
        self.fixes[fix].time()
    }

    pub fn altitude(&self, fix: usize) -> i32 {
        self.fixes[fix].altitude()
    }

    pub fn position(&self, fix: usize) -> Position {
        self.positions[fix]
    }

    /// Returns an upper bound in meters for the length of the track between two
    /// fixes.
    pub fn track(&self, from: usize, to: usize) -> f64 {
        self.track[to] - self.track[from]
    }

    /// Returns a limit for the slope of [`Self::max_distance()`] for all chords
    /// between the fixes.
    pub fn slope(&self) -> f64 {
        self.slope
    }

    /// Returns the geodesic distance between two fixes in meters.
    pub fn distance(&self, a: usize, b: usize) -> f64 {
        self.ellipsoid.distance(&self.fixes[a], &self.fixes[b])
    }

    /// Returns an upper bound in meters for [`Self::distance()`] that needs no
    /// geodesic calculation.
    #[inline]
    pub fn max_distance(&self, a: usize, b: usize) -> f64 {
        self.positions[a].max_distance(self.positions[b])
    }

    /// Searches for successive finishes often use the same long legs. Keep
    /// one pair of fixes per slot, so a collision only costs a calculation.
    pub fn cached_distance(&mut self, a: usize, b: usize) -> f64 {
        const SLOTS: usize = 8_192;
        if self.distances.is_empty() {
            self.distances.resize(SLOTS, (usize::MAX, usize::MAX, 0.));
        }
        let slot = a.wrapping_mul(65_599).wrapping_add(b) % SLOTS;
        let (start, end, distance) = self.distances[slot];
        if (start, end) == (a, b) {
            return distance;
        }
        let distance = self.distance(a, b);
        self.distances[slot] = (a, b, distance);
        distance
    }

    /// Returns the distance between two fixes in meters, or an upper bound that
    /// is at most 5 cm too long.
    ///
    /// `bound` is the result of [`Self::max_distance()`] for the same fixes.
    pub fn estimate(&mut self, a: usize, b: usize, bound: f64) -> f64 {
        if bound <= MAX_ESTIMATE {
            bound
        } else {
            self.cached_distance(a, b)
        }
    }

    /// Returns the lowest altitude in a span in meters.
    pub fn lowest_altitude(&self, span: Span) -> i32 {
        if span.len == 1 {
            self.altitude(span.start)
        } else {
            self.summaries[span.middle()].lowest
        }
    }

    /// Returns the *deviation* of a span in meters.
    ///
    /// This is an upper bound for the chord from each position in the span to
    /// the linear interpolation by index between its first and its last
    /// position.
    pub fn deviation(&self, span: Span) -> f64 {
        if span.len == 1 {
            0.
        } else {
            self.summaries[span.middle()].deviation
        }
    }

    /// Returns the chord in meters from a fix to the linear interpolation by
    /// index between two others.
    pub fn deviation_from_line(&self, from: usize, to: usize, fix: usize) -> f64 {
        let t = (fix - from) as f64 / (to - from) as f64;
        let line = self.positions[from].interpolate(self.positions[to], t);
        self.positions[fix].chord(line)
    }

    /// Combines the summaries of the two halves of a span.
    ///
    /// The line over the span and the line over a half meet at the outer end of
    /// the half. The chord between them increases linearly to the inner end, so
    /// its largest value is the one at the inner end.
    fn summarize(&self, span: Span) -> Summary {
        let halves = span.halves();
        let [left, right] = halves.map(|half| self.lowest_altitude(half));
        let inner_ends = [halves[0].last(), halves[1].start];
        let deviations = [0, 1].map(|i| {
            let line = self.deviation_from_line(span.start, span.last(), inner_ends[i]);
            self.deviation(halves[i]) + line
        });
        Summary {
            lowest: left.min(right),
            deviation: deviations[0].max(deviations[1]),
        }
    }

    /// Returns the first fix from `first` on that is not above the ceiling.
    ///
    /// `finish` must be such a fix.
    pub fn first_valid_start(&self, first: usize, finish: usize, ceiling: i32) -> usize {
        let mut fix = first;
        while self.altitude(fix) > ceiling {
            // Skips the longest span that starts here and is above the ceiling.
            let above = Span::containing(fix, finish)
                .take_while(|span| span.start == fix && self.lowest_altitude(*span) > ceiling);
            fix += above.last().map_or(1, |span| span.len);
        }
        fix
    }

    /// Returns the path through all given fixes.
    ///
    /// `distance` returns the length of a leg between two fixes in meters.
    pub fn connect(
        &mut self,
        fixes: &[usize],
        distance: impl Fn(&mut Self, usize, usize) -> f64,
    ) -> Path {
        let legs = fixes.windows(2).enumerate();
        legs.fold(Path::at(fixes[0]), |path, (i, leg)| {
            path.extend(i, leg[1], distance(self, leg[0], leg[1]))
        })
    }
}
