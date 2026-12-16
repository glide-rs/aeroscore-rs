use crate::geodesic::Position;

/// An aligned range of indices with a power of two as length.
///
/// The indices are those of fixes or of the samples of a row. The start is a
/// multiple of the length. Thus the middle index identifies a span with at
/// least two indices, and a list can store the values of the span there.
#[derive(Clone, Copy)]
pub struct Span {
    pub start: usize,
    pub len: usize,
}

impl Span {
    /// Returns the longest spans that together cover all indices below `end`.
    ///
    /// The spans with the highest indices come first.
    pub fn cover(end: usize) -> impl Iterator<Item = Self> {
        Self::cover_from(0, end)
    }

    /// Returns the longest spans that together cover the indices from `start`
    /// up to but not including `end`.
    ///
    /// The spans with the highest indices come first.
    pub fn cover_from(start: usize, mut end: usize) -> impl Iterator<Item = Self> {
        std::iter::from_fn(move || {
            (end > start).then(|| {
                // The length divides `end` for alignment, and the span starts
                // at or after `start`.
                let len = 1 << end.trailing_zeros().min((end - start).ilog2());
                end -= len;
                Self { start: end, len }
            })
        })
    }

    /// Returns the spans with at least two indices that contain `index` and
    /// have no index at or after `end`.
    ///
    /// The shortest span comes first. If `end` is `index + 1`, these are the
    /// spans that end at `index`.
    pub fn containing(index: usize, end: usize) -> impl Iterator<Item = Self> {
        std::iter::successors(Some(2), |len| Some(len * 2))
            .map(move |len| Self {
                start: index / len * len,
                len,
            })
            .take_while(move |span| span.start + span.len <= end)
    }

    pub fn middle(self) -> usize {
        self.start + self.len / 2
    }

    pub fn last(self) -> usize {
        self.start + self.len - 1
    }

    pub fn halves(self) -> [Self; 2] {
        let len = self.len / 2;
        [self.start, self.middle()].map(|start| Self { start, len })
    }

    /// Visits the span and, if `split` returns true, its halves from left to
    /// right. The iterative walk lets the compiler inline the whole search.
    #[inline(always)]
    pub fn visit(self, mut split: impl FnMut(Self) -> bool) {
        let mut span = self;
        loop {
            if split(span) {
                debug_assert!(span.len > 1);
                span.len /= 2;
                continue;
            }
            let start = span.start + span.len;
            if start == self.start + self.len {
                break;
            }
            // The next right half can be several levels up. Its start is a
            // multiple of its length, but not of twice its length.
            span = Self {
                start,
                len: 1 << start.trailing_zeros(),
            };
        }
    }

    /// Returns the first even, first odd, last even, and last odd index of a
    /// span with at least two indices.
    ///
    /// Such a span starts at an even index.
    pub fn ends(self) -> [usize; 4] {
        [self.start, self.start + 1, self.last() - 1, self.last()]
    }

    /// Returns the *interpolation error* in meters for `N` path lengths.
    ///
    /// This is an upper bound for the error of a linear interpolation between
    /// the [`Self::ends()`].
    ///
    /// `slope` must be at least the largest slope of the distance bound
    /// [`max_distance()`](crate::geodesic::max_distance) for all chords between
    /// the positions.
    ///
    /// The even indices and the odd indices have their own interpolation, so
    /// positions that alternate between two sides add almost no error. Let P
    /// and L interpolate the positions and the lengths. For each index i, the
    /// result is at least
    ///
    /// ```text
    /// length(i) - L(i) + slope * chord(position(i), P(i))
    /// ```
    ///
    /// For a position q, the function `L + max_distance(chord(P, q))` is
    /// convex, so its maximum is at one of the ends. If the position `P(i)`
    /// moves to `position(i)`, the chord to q changes by at most the chord
    /// between these two positions. The distance bound then changes by at most
    /// `slope` times this chord. The maximum plus the error thus bounds
    /// `length(i) + distance(i, q)` for all indices.
    ///
    /// `error` returns the result for a half. The result for the span adds the
    /// same expression for the difference between the interpolations of the
    /// half and of the span. This expression is also convex, so the ends of the
    /// half are sufficient.
    pub fn interpolation_error<const N: usize>(
        self,
        slope: f64,
        position: impl Fn(usize) -> Position,
        lengths: impl Fn(usize) -> [f64; N],
        error: impl Fn(Self) -> [f64; N],
    ) -> [f64; N] {
        let mut result = [0f64; N];
        // Up to four indices are all ends.
        if self.len <= 4 {
            return result;
        }
        for half in self.halves() {
            let half_error = error(half);
            for i in half.ends() {
                let left = self.start + i % 2;
                let right = left + self.len - 2;
                let t = (i - left) as f64 / (right - left) as f64;
                let line = position(left).interpolate(position(right), t);
                let margin = slope * position(i).chord(line);
                let [from, to, length] = [left, right, i].map(&lengths);
                for k in 0..N {
                    let expected = from[k] + (to[k] - from[k]) * t;
                    result[k] = result[k].max(half_error[k] + margin + length[k] - expected);
                }
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ranges(spans: impl Iterator<Item = Span>) -> Vec<(usize, usize)> {
        spans.map(|span| (span.start, span.last())).collect()
    }

    #[test]
    fn spans() {
        assert_eq!(ranges(Span::cover(0)), []);
        assert_eq!(ranges(Span::cover(13)), [(12, 12), (8, 11), (0, 7)]);
        assert_eq!(
            ranges(Span::cover_from(5, 13)),
            [(12, 12), (8, 11), (6, 7), (5, 5)]
        );
        assert_eq!(ranges(Span::cover_from(8, 8)), []);
        assert_eq!(ranges(Span::containing(5, 13)), [(4, 5), (4, 7), (0, 7)]);
        assert_eq!(ranges(Span::containing(12, 13)), []);
    }

    #[test]
    fn visit_skips_pruned_halves_in_depth_first_order() {
        let mut visited = Vec::new();
        Span { start: 8, len: 8 }.visit(|span| {
            visited.push((span.start, span.len));
            span.len > 1 && span.start < 10
        });
        assert_eq!(
            visited,
            [(8, 8), (8, 4), (8, 2), (8, 1), (9, 1), (10, 2), (12, 4)]
        );
    }
}
