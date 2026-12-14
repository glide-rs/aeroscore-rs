use crate::Fix;
use crate::geodesic::Ellipsoid;

/// A brute-force solver for free distance.
///
/// It calculates the distances between all different places of a flight in
/// advance. It also needs one dynamic program for each different altitude. A
/// long flight is thus only practical if it has few places and few altitudes.
pub struct Oracle {
    altitudes: Vec<i32>,
    /// The index of the place of each fix.
    ///
    /// Fixes with the same latitude and longitude have the same place.
    places: Vec<usize>,
    /// The distances in meters from each place to all places.
    distances: Vec<Vec<f64>>,
}

impl Oracle {
    pub fn new(fixes: &[Fix]) -> Self {
        let mut positions: Vec<Fix> = Vec::new();
        let places = fixes
            .iter()
            .map(|fix| {
                let is_same =
                    |p: &Fix| p.latitude() == fix.latitude() && p.longitude() == fix.longitude();
                positions.iter().position(is_same).unwrap_or_else(|| {
                    positions.push(*fix);
                    positions.len() - 1
                })
            })
            .collect();

        let ellipsoid = Ellipsoid::wgs84();
        let distances = positions
            .iter()
            .map(|a| positions.iter().map(|b| ellipsoid.distance(a, b)).collect())
            .collect();

        Self {
            altitudes: fixes.iter().map(Fix::altitude).collect(),
            places,
            distances,
        }
    }

    /// Returns the length in meters of the longest route with `legs` legs
    /// through the first `n` fixes.
    ///
    /// For each finish altitude, a dynamic program adds one leg at a time to
    /// all paths with a valid start.
    pub fn longest_length(&self, n: usize, legs: usize) -> f64 {
        let altitudes = &self.altitudes[..n];
        let mut finish_altitudes = altitudes.to_vec();
        finish_altitudes.sort_unstable();
        finish_altitudes.dedup();

        let mut longest = f64::NEG_INFINITY;
        for finish_altitude in finish_altitudes {
            let mut lengths: Vec<_> = altitudes
                .iter()
                .map(|&start| {
                    if start <= finish_altitude + 1000 {
                        0.
                    } else {
                        f64::NEG_INFINITY
                    }
                })
                .collect();
            for _ in 0..legs {
                lengths = self.add_leg(&lengths);
            }
            for (length, &altitude) in lengths.iter().zip(altitudes) {
                if altitude == finish_altitude {
                    longest = longest.max(*length);
                }
            }
        }
        longest
    }

    /// Takes the length of the longest path to each fix, and returns the
    /// lengths for one more leg.
    ///
    /// The new leg can start and end at the same fix.
    fn add_leg(&self, lengths: &[f64]) -> Vec<f64> {
        let mut longest_at = vec![f64::NEG_INFINITY; self.distances.len()];
        lengths
            .iter()
            .zip(&self.places)
            .map(|(&length, &place)| {
                longest_at[place] = longest_at[place].max(length);
                longest_at
                    .iter()
                    .zip(&self.distances[place])
                    .map(|(length, leg)| length + leg)
                    .fold(f64::NEG_INFINITY, f64::max)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{Rng, traces};
    use claims::assert_le;

    /// Tries all routes that continue a path from `start` to `last` with `legs`
    /// more legs.
    ///
    /// Returns the largest length of these legs in meters.
    fn enumerate(fixes: &[Fix], start: usize, last: usize, legs: usize) -> f64 {
        if legs == 0 {
            return if fixes[start].altitude() - fixes[last].altitude() <= 1000 {
                0.
            } else {
                f64::NEG_INFINITY
            };
        }
        let ellipsoid = Ellipsoid::wgs84();
        (last..fixes.len())
            .map(|next| {
                let leg = ellipsoid.distance(&fixes[last], &fixes[next]);
                leg + enumerate(fixes, start, next, legs - 1)
            })
            .fold(f64::NEG_INFINITY, f64::max)
    }

    #[test]
    fn longest_length_matches_enumeration() {
        for seed in 0..5 {
            for (name, mut fixes) in traces::scenarios(seed, 7) {
                if seed == 4 {
                    fixes = traces::with_jumps(&mut Rng::new(seed), &fixes, 3);
                }
                let oracle = Oracle::new(&fixes);
                for legs in [1, 2, 4] {
                    let expected = (0..fixes.len())
                        .map(|start| enumerate(&fixes, start, start, legs))
                        .fold(f64::NEG_INFINITY, f64::max);
                    let actual = oracle.longest_length(fixes.len(), legs);
                    assert_le!((actual - expected).abs(), 1e-6, "{name}, {legs} legs");
                }
            }
        }
    }
}
