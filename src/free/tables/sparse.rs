//! Valid prefixes for a ceiling that few projections need.
//!
//! A [row](Row) bounds the paths through all fixes, including those between
//! samples. Only a turnpoint that can still improve the route needs a search
//! for its prefix. Each search tries one fewer leg, down to a valid start.
//!
//! A search can skip a gain of [`TOLERANCE`] meters over the longer of its
//! best path and the requested minimum. For a prefix of `k` legs this can
//! hide at most `k * TOLERANCE` meters. A prefix without a ceiling has a
//! smaller [tolerance](crate::free::SEARCH_TOLERANCE).

use super::{BOUND_PADDING, FreeDistance, Path, Span};
use crate::free::rows::Row;
use std::collections::HashMap;

/// The maximum gain in meters that each leg can lose.
const TOLERANCE: f64 = 0.001;

/// Keep the row and its prefixes within the space of a complete table for
/// 54,000 fixes. Another allocation would double the size of the map.
const MAX_PREFIXES: usize = 3584;

/// The sparse search reached its limit on stored prefixes or visited spans.
#[derive(Debug)]
pub struct FullTable;

/// Bounds and search results for one start altitude ceiling in meters.
pub struct Sparse {
    ceiling: i32,
    /// Bounds for all paths through each span of turnpoints.
    pub row: Row,
    /// The key is the zero-based end fix and the number of legs.
    prefixes: HashMap<(usize, usize), Prefix>,
}

#[derive(Clone, Copy)]
enum Prefix {
    /// The longest valid path within the tolerance.
    Path(Path),
    /// No path beat this minimum in meters by more than the tolerance.
    /// A lower minimum needs a new search.
    Limit(f64),
}

impl Sparse {
    /// Starts a table for paths with a start at or below `ceiling` meters.
    ///
    /// The first fix must be a valid start.
    pub fn new(ceiling: i32) -> Self {
        Self {
            ceiling,
            row: Row::projection(ceiling),
            prefixes: HashMap::new(),
        }
    }

    /// Finds a valid path with `legs` legs to the zero-based fix index `end`.
    ///
    /// If no path exceeds `minimum` meters within the tolerance, any valid
    /// path suffices. For zero legs the caller must check the start first.
    ///
    /// # Errors
    ///
    /// Returns [`FullTable`] if the cache is full or the search needs more
    /// spans than the step has left. Only completed searches enter the cache.
    pub fn path(
        &mut self,
        free: &mut FreeDistance,
        end: usize,
        legs: usize,
        minimum: f64,
        remaining: &mut usize,
    ) -> Result<Path, FullTable> {
        let path = free.path(end, legs);
        if free.is_valid(&path, self.ceiling) {
            return Ok(path);
        }
        let cached = self.prefixes.get(&(end, legs)).copied();
        if let Some(Prefix::Path(path)) = cached {
            return Ok(path);
        }

        let k = legs - 1;
        let direct = Path::at(0).extend(k, end, free.trace.cached_distance(0, end));
        if matches!(cached, Some(Prefix::Limit(limit)) if limit <= minimum) {
            return Ok(direct);
        }
        let mut search = Search {
            end,
            legs: k,
            minimum,
            best: direct,
        };
        // The last turnpoint of the unrestricted path often gives a good
        // lower bound even when its start is too high.
        let previous = path.last_turnpoint(legs);
        if k > 0 && previous < end {
            let needed = minimum - free.trace.max_distance(previous, end);
            let prefix = self.path(free, previous, k, needed, remaining)?;
            search.offer(free, previous, prefix);
        }
        for span in Span::cover(end) {
            search.improve(free, self, span, remaining)?;
        }
        if self.prefixes.len() >= MAX_PREFIXES {
            return Err(FullTable);
        }
        let prefix = if search.best.length >= minimum {
            Prefix::Path(search.best)
        } else {
            Prefix::Limit(minimum)
        };
        self.prefixes.insert((end, legs), prefix);
        Ok(search.best)
    }
}

/// A search for the fix before the last leg of a prefix.
struct Search {
    end: usize,
    /// Number of legs before the last one.
    legs: usize,
    minimum: f64,
    best: Path,
}

impl Search {
    fn offer(&mut self, free: &mut FreeDistance, fix: usize, prefix: Path) {
        let distance = free.trace.cached_distance(fix, self.end);
        if prefix.length + distance > self.best.length {
            self.best = prefix.extend(self.legs, self.end, distance);
        }
    }

    /// Splits a span only if both the row and the unrestricted prefixes
    /// leave room for a longer path.
    fn improve(
        &mut self,
        free: &mut FreeDistance,
        table: &mut Sparse,
        span: Span,
        remaining: &mut usize,
    ) -> Result<(), FullTable> {
        *remaining = remaining.checked_sub(1).ok_or(FullTable)?;
        let limit = self.best.length.max(self.minimum) + TOLERANCE;
        let k = self.legs;
        if k == 0 {
            if free.lowest_altitude(span) > table.ceiling {
                return Ok(());
            }
        } else {
            let goal = free.trace.position(self.end);
            if table.row.upper_bound(&free.trace, span, k, goal) <= limit {
                return Ok(());
            }
        }
        let via = |i| free.path_length(i, k) + free.trace.max_distance(i, self.end);
        if span.len > 1 {
            let error = free.summaries[span.middle()].error[k] + BOUND_PADDING;
            if span.ends().into_iter().any(|i| via(i) + error > limit) {
                for half in span.halves() {
                    self.improve(free, table, half, remaining)?;
                }
            }
        } else if via(span.start) > limit {
            let fix = span.start;
            let bound = free.trace.max_distance(fix, self.end);
            let prefix = table.path(free, fix, k, limit - bound, remaining)?;
            if prefix.length + bound > limit {
                self.offer(free, fix, prefix);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::RouteSet;
    use crate::testing::fix;

    #[test]
    fn a_lower_minimum_reopens_a_prefix() {
        let mut free = FreeDistance::new(RouteSet::FREE_5_TURNPOINTS);
        free.push(fix(0., 0., 500));
        free.push(fix(0., 2., 1001));
        free.push(fix(0., 1., 1000));
        for _ in 3..64 {
            free.push(fix(0., 0., 500));
        }
        while !free.is_final() {
            free.step();
        }
        let mut table = Sparse::new(1000);
        while !table.row.prepare(&free.trace, 63) {}
        assert_eq!(free.path(63, 1).start(), 1);
        let mut budget = 1000;
        table.path(&mut free, 63, 1, 150_000., &mut budget).unwrap();
        assert!(matches!(table.prefixes[&(63, 1)], Prefix::Limit(_)));

        // A partial search must leave the previous limit intact.
        let mut short = 1;
        assert!(table.path(&mut free, 63, 1, 0., &mut short).is_err());
        let path = table.path(&mut free, 63, 1, 0., &mut budget).unwrap();
        assert_eq!(path.start(), 2);
        assert_eq!(path.length, free.trace.distance(2, 63));
        assert!(matches!(table.prefixes[&(63, 1)], Prefix::Path(_)));
    }
}
