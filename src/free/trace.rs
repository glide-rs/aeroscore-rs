use crate::Fix;
use crate::geodesic::{Ellipsoid, FAR_SLOPE, NEAR_SLOPE, Position};

/// The largest chord in meters from the first fix for [`NEAR_SLOPE`].
///
/// The chord between two such fixes is at most 4,000 km.
const NEAR_LIMIT: f64 = 2_000_000.;

/// The fixes of a flight, and values that depend only on them.
///
/// The *track* connects the recorded fixes in order. The track between two
/// fixes is at least as long as each path between them.
pub struct Trace {
    ellipsoid: Ellipsoid,
    fixes: Vec<Fix>,
    positions: Vec<Position>,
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
        self.fixes.push(fix);
        self.positions.push(position);
        self.lowest.push(lowest);
        self.track.push(track);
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

    /// Returns the distance bound for two fixes in meters.
    ///
    /// This is an upper bound for [`Self::distance()`] that needs no geodesic
    /// calculation.
    #[inline]
    pub fn max_distance(&self, a: usize, b: usize) -> f64 {
        self.positions[a].max_distance(self.positions[b])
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
