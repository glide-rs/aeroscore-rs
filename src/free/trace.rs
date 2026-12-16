use crate::Fix;
use crate::geodesic::{Ellipsoid, FAR_SLOPE, NEAR_LIMIT, NEAR_SLOPE, Position};

/// The number of slots for legs with different finishes. Must be a power of two.
const LEG_SLOTS: usize = 4096;

/// The fixes of a flight, and values that depend only on them.
///
/// The *track* connects the recorded fixes in order. The track between two
/// fixes is at least as long as each path between them.
pub struct Trace {
    ellipsoid: Ellipsoid,
    fixes: Vec<Fix>,
    positions: Vec<Position>,
    /// The first fix in each run of identical coordinates.
    places: Vec<usize>,
    /// The last end and distance in meters for each start place.
    distances: Vec<(usize, f64)>,
    /// Searches with different ceilings often return to an earlier finish.
    recent_legs: Vec<(u64, f64)>,
    /// The last end and distance bounds for each even and odd pair of fixes.
    bounds: Vec<(usize, [f64; 2])>,
    /// The lowest altitude from the first fix to each fix in meters.
    lowest: Vec<i32>,
    /// The length of the track from the first fix to each fix in meters.
    track: Vec<f64>,
    slope: f64,
}

impl Trace {
    pub fn new() -> Self {
        Self {
            ellipsoid: Ellipsoid::wgs84(),
            fixes: Vec::new(),
            positions: Vec::new(),
            places: Vec::new(),
            distances: Vec::new(),
            recent_legs: Vec::new(),
            bounds: Vec::new(),
            lowest: Vec::new(),
            track: Vec::new(),
            slope: NEAR_SLOPE,
        }
    }

    pub fn push(&mut self, fix: Fix) {
        let position = Position::from(&fix);
        let first = self.positions.first().unwrap_or(&position);
        if position.chord(*first) > NEAR_LIMIT {
            self.slope = FAR_SLOPE;
        }

        let (lowest, track) = match (self.fixes.last(), self.lowest.last(), self.track.last()) {
            (Some(previous), Some(&lowest), Some(track)) => (
                lowest.min(fix.altitude()),
                track + self.ellipsoid.distance(previous, &fix),
            ),
            _ => (fix.altitude(), 0.),
        };

        // A logger can repeat a position many times before takeoff. These
        // fixes share distances even when they have different altitudes.
        let place = if let Some(last) = self.fixes.last()
            && last.latitude().to_bits() == fix.latitude().to_bits()
            && last.longitude().to_bits() == fix.longitude().to_bits()
        {
            self.places[self.len() - 1]
        } else {
            self.len()
        };
        self.places.push(place);
        self.distances.push((usize::MAX, 0.));
        self.fixes.push(fix);
        if self.len().is_multiple_of(2) {
            self.bounds.push((usize::MAX, [0.; 2]));
        }
        self.positions.push(position);
        self.lowest.push(lowest);
        self.track.push(track);
    }

    pub fn ellipsoid(&self) -> &Ellipsoid {
        &self.ellipsoid
    }

    pub fn fixes(&self) -> &[Fix] {
        &self.fixes
    }

    pub fn len(&self) -> usize {
        self.fixes.len()
    }

    /// Returns a limit for the slope of [`Self::max_distance()`] for all chords
    /// between the fixes.
    pub fn slope(&self) -> f64 {
        self.slope
    }

    pub fn altitude(&self, fix: usize) -> i32 {
        self.fixes[fix].altitude()
    }

    pub fn position(&self, fix: usize) -> Position {
        self.positions[fix]
    }

    /// Returns the geodesic distance between two fixes in meters.
    pub fn distance(&self, a: usize, b: usize) -> f64 {
        self.ellipsoid.distance(&self.fixes[a], &self.fixes[b])
    }

    /// Searches with different numbers of legs often need the same last leg.
    pub fn cached_distance(&mut self, a: usize, b: usize) -> f64 {
        let (start, end) = (self.places[a], self.places[b]);
        let (previous, distance) = self.distances[start];
        if previous == end {
            return distance;
        }
        if self.recent_legs.is_empty() {
            self.recent_legs.resize(LEG_SLOTS, (u64::MAX, 0.));
        }
        // Pack the two 32-bit fix indices and use the high bits of the product
        // so that both indices affect the slot. A collision only costs a miss.
        let key = (start as u64) << 32 | end as u64;
        let slot = (key.wrapping_mul(0x9e37_79b9_7f4a_7c15) >> (64 - LEG_SLOTS.ilog2())) as usize;
        let (stored, cached) = self.recent_legs[slot];
        let distance = if stored == key {
            cached
        } else {
            let distance = self.distance(start, end);
            self.recent_legs[slot] = (key, distance);
            distance
        };
        self.distances[start] = (end, distance);
        distance
    }

    /// Returns the distance bound for two fixes in meters.
    ///
    /// This is an upper bound for [`Self::distance()`] that needs no geodesic
    /// calculation.
    #[inline]
    pub fn max_distance(&self, a: usize, b: usize) -> f64 {
        self.positions[a].max_distance(self.positions[b])
    }

    /// Returns the distance bounds from an even fix and its successor to `end`.
    ///
    /// A span and its halves share the pairs of fixes at their outer ends.
    /// Searches with different numbers of legs also use the same pairs.
    pub fn max_distance_pair(&mut self, first: usize, end: usize) -> [f64; 2] {
        debug_assert!(first.is_multiple_of(2));
        let (previous, bounds) = self.bounds[first / 2];
        if previous == end {
            return bounds;
        }
        let bounds = [first, first + 1].map(|i| self.max_distance(i, end));
        self.bounds[first / 2] = (end, bounds);
        bounds
    }

    /// Returns the length of the track between two fixes in meters.
    pub fn track(&self, from: usize, to: usize) -> f64 {
        self.track[to] - self.track[from]
    }

    /// Returns the first fix that is not above the ceiling, or the number of
    /// fixes if all of them are above it.
    pub fn first_valid_start(&self, ceiling: i32) -> usize {
        self.lowest.partition_point(|&lowest| lowest > ceiling)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::fix;

    #[test]
    fn distances_with_repeated_positions() {
        let mut trace = Trace::new();
        for fix in [
            fix(50., 6., 1500),
            fix(50., 6., 400),
            fix(50., 7., 600),
            fix(50., 7., 700),
            fix(50.000_000_001, 7., 700),
        ] {
            trace.push(fix);
        }
        for end in [0, 2, 3, 4, 2] {
            for start in [0, 1] {
                assert_eq!(
                    trace.cached_distance(start, end),
                    trace.distance(start, end)
                );
            }
        }
    }

    #[test]
    fn distances_after_revisiting_finishes() {
        let mut trace = Trace::new();
        for i in 0..100 {
            trace.push(fix(50., 6. + i as f64 / 100., 500));
        }
        for end in (1..100).chain((1..100).rev()) {
            for start in 0..end {
                assert_eq!(
                    trace.cached_distance(start, end),
                    trace.distance(start, end)
                );
            }
        }
    }

    #[test]
    fn distance_bounds_for_pairs() {
        let mut trace = Trace::new();
        for i in 0..6 {
            trace.push(fix(50., 6. + i as f64, 500));
        }
        for end in [4, 4, 5, 4] {
            for first in [0, 2] {
                let expected = [first, first + 1].map(|i| trace.max_distance(i, end));
                assert_eq!(trace.max_distance_pair(first, end), expected);
            }
        }
    }
}
