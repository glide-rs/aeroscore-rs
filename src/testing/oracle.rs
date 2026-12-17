use crate::Fix;
use crate::geodesic::Ellipsoid;

/// The largest number of legs of a route.
const MAX_LEGS: usize = 6;

/// A brute-force solver for free distance.
///
/// It calculates the distances between all different places of a flight in
/// advance. It also needs one dynamic program for each different altitude. A
/// long flight is thus only practical if it has few places and few altitudes.
pub struct Oracle {
    /// The lengths in meters of the longest valid routes that finish at each
    /// fix, for 0 to [`MAX_LEGS`] legs.
    ///
    /// Later fixes have no effect on them.
    lengths: Vec<[f64; MAX_LEGS + 1]>,
}

impl Oracle {
    /// For each finish altitude, a dynamic program adds one leg at a time to
    /// all paths with a valid start.
    pub fn new(fixes: &[Fix]) -> Self {
        let mut positions: Vec<Fix> = Vec::new();
        let places: Vec<_> = fixes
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
        let distances: Vec<Vec<_>> = positions
            .iter()
            .map(|a| positions.iter().map(|b| ellipsoid.distance(a, b)).collect())
            .collect();

        let mut finish_altitudes: Vec<_> = fixes.iter().map(Fix::altitude).collect();
        finish_altitudes.sort_unstable();
        finish_altitudes.dedup();

        let mut lengths = vec![[f64::NEG_INFINITY; MAX_LEGS + 1]; fixes.len()];
        for finish_altitude in finish_altitudes {
            let mut paths: Vec<_> = fixes
                .iter()
                .map(|start| {
                    if start.altitude() <= finish_altitude + 1000 {
                        0.
                    } else {
                        f64::NEG_INFINITY
                    }
                })
                .collect();
            for legs in 0..=MAX_LEGS {
                if legs > 0 {
                    paths = add_leg(&paths, &places, &distances);
                }
                for ((lengths, fix), path) in lengths.iter_mut().zip(fixes).zip(&paths) {
                    if fix.altitude() == finish_altitude {
                        lengths[legs] = *path;
                    }
                }
            }
        }
        Self { lengths }
    }

    /// Returns the length in meters of the longest route with `legs` legs
    /// through the first `n` fixes.
    pub fn longest_length(&self, n: usize, legs: usize) -> f64 {
        let lengths = self.lengths[..n].iter().map(|lengths| lengths[legs]);
        lengths.fold(f64::NEG_INFINITY, f64::max)
    }
}

/// Takes the length of the longest path to each fix, and returns the lengths for
/// one more leg.
///
/// The new leg can start and end at the same fix. `places` has the index of the
/// place of each fix. Fixes with the same latitude and longitude have the same
/// place. `distances` has the distances in meters from each place to all places.
fn add_leg(lengths: &[f64], places: &[usize], distances: &[Vec<f64>]) -> Vec<f64> {
    let mut longest_at = vec![f64::NEG_INFINITY; distances.len()];
    lengths
        .iter()
        .zip(places)
        .map(|(&length, &place)| {
            longest_at[place] = longest_at[place].max(length);
            longest_at
                .iter()
                .zip(&distances[place])
                .map(|(length, leg)| length + leg)
                .fold(f64::NEG_INFINITY, f64::max)
        })
        .collect()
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
                for n in 1..=fixes.len() {
                    for legs in [1, 2, 4, 6] {
                        let expected = (0..n)
                            .map(|start| enumerate(&fixes[..n], start, start, legs))
                            .fold(f64::NEG_INFINITY, f64::max);
                        let actual = oracle.longest_length(n, legs);
                        let difference = (actual - expected).abs();
                        assert_le!(difference, 1e-6, "{name}, {n} fixes, {legs} legs");
                    }
                }
            }
        }
    }
}
