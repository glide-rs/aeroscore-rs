//! The longest speed routes of a growing flight.
//!
//! A *speed route* is a [`Path`] with at most two or at most three turnpoints.
//! Two rules limit its start:
//!
//! - The time from the start to the finish is at most [`MAX_SPEED_DURATION`].
//! - The altitude of the start is not higher than the altitude of the finish.
//!   The altitude of the finish is the *ceiling*.
//!
//! The finish of a route decides both limits for all parts of the route. Its
//! [`Window`] begins at the *earliest valid start*, the first fix that obeys
//! both rules. A later start is *valid* if it is not above the ceiling. A path
//! is valid if its start is.
//!
//! # Search
//!
//! A *search* finds the longest valid path with a fixed end and a fixed number
//! of legs, if it is longer than a given length. It looks for the best *last
//! turnpoint*. The part of the path before the last leg is its *prefix*.
//!
//! The optimizer examines one finish after the other, with one search for each
//! number of turnpoints. The path must be longer than the longest known route.
//! A search needs an upper bound for the prefixes to a possible last turnpoint.
//! If no stored result is sufficient, it waits for another search with one leg
//! less that ends at this fix. The active search is always the last one in the
//! list.
//!
//! The result of a search is a [`Prefix`]. It has an upper bound for all valid
//! prefixes to its fix, also if the search found none that is long enough. The
//! bound stays correct for a later earliest valid start and for a lower
//! ceiling, because both only remove starts. It is also correct for a higher
//! ceiling, up to the lowest altitude that the search had to exclude.
//!
//! Many finishes can wait, for example after a restart of an app. The optimizer
//! then first [tries](SpeedRoutes::try_routes) some simple routes to the later
//! finishes. A long known route excludes many finishes without a search.
//!
//! # Pruning
//!
//! Two bounds can exclude a complete finish. A route is not longer than the
//! [track](Trace) from the earliest valid start. It is also not longer than its
//! number of legs multiplied by the longest distance between two fixes in the
//! time range. The second bound excludes the finishes during a wait on the
//! ground and on repeated circles.
//!
//! A search examines [`Span`]s of fixes. It drops a span if no path with the
//! last turnpoint in it can be long enough. Otherwise, it splits the span, down
//! to single fixes. [`SpeedRoutes::examine_turnpoints()`] explains the bounds.
//! The [`samples`] give a first bound for the prefixes, so that only short
//! spans need other searches.
//!
//! # Accuracy
//!
//! Each route is at most 1 m shorter than the longest one, plus rounding
//! errors. A finish loses at most one of these lengths:
//!
//! - [`FINISH_TOLERANCE`] and four times [`LEG_TOLERANCE`], if the finish needs
//!   no search.
//! - 0.97 m in a search: a route must be [`MIN_GAIN`] longer than the known
//!   one. Each leg adds its value from [`SEARCH_TOLERANCE`]. An [estimated
//!   length](Trace::estimate()) can be 0.2 m too long. This is not an
//!   additional loss, because it is less than [`MIN_GAIN`].
//!
//! The optimizer measures the length of each route exactly, so the errors of
//! different finishes do not add up.
//!
//! # Cost
//!
//! The memory is proportional to the number of fixes. The results of searches
//! need the most memory for each fix, but the optimizer keeps them only for the
//! time range of one finish.
//!
//! The time has no useful limit. The calculation is slow if many routes have
//! almost the same length. The worst known flights are straight lines of two
//! hours with a GPS noise of some meters. One finish can then need more than
//! 100 ms on a desktop computer.

mod samples;
#[cfg(test)]
mod tests;
mod trace;

use crate::geodesic::max_excess;
use crate::path::Path;
use crate::rules::MAX_SPEED_DURATION;
use crate::span::Span;
use crate::{Fix, RouteSet};
use samples::Samples;
use std::collections::VecDeque;
use trace::Trace;

/// The largest number of legs of a stored prefix.
const PREFIX_LEGS: usize = Turnpoints::Three.legs() - 1;

/// The possible gain in meters that a search ignores, for each number of legs.
///
/// A search uses the stored results of the searches with fewer legs, so a path
/// can lose the sum of all values up to its number of legs. Most searches are
/// for two or three legs, so they get the largest values.
const SEARCH_TOLERANCE: [f64; PREFIX_LEGS + 2] = [0., 0.06, 0.3, 0.3, 0.06];

/// The length in meters by which a route must exceed the longest known one.
///
/// It must be at least the error of the [estimated length](Trace::estimate())
/// of four legs.
const MIN_GAIN: f64 = 0.25;

/// The possible gain in meters for which a finish needs no search.
const FINISH_TOLERANCE: f64 = 0.9;

/// The possible error in meters of the longest distance between two fixes.
const LEG_TOLERANCE: f64 = 0.01;

/// The smallest number of fixes in a span for which a search uses only the
/// bounds from the [`samples`].
///
/// The exact prefixes at the ends of a long span need much time, and they
/// seldom exclude it.
const LONG_SPAN: usize = 128;

/// The number of finishes between two calls of [`SpeedRoutes::try_routes()`].
const TRY_INTERVAL: usize = 64;

/// The largest number of spans that one [step](SpeedRoutes::step()) examines.
const SPANS_PER_STEP: usize = 16;

/// The largest permitted number of turnpoints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turnpoints {
    Two,
    Three,
}

impl Turnpoints {
    const fn legs(self) -> usize {
        match self {
            Self::Two => 3,
            Self::Three => 4,
        }
    }

    pub fn route(self) -> RouteSet {
        match self {
            Self::Two => RouteSet::SPEED_2_TURNPOINTS,
            Self::Three => RouteSet::SPEED_3_TURNPOINTS,
        }
    }
}

/// Finds the longest speed routes with at most two and at most three
/// turnpoints.
pub struct SpeedRoutes {
    selected: RouteSet,
    trace: Trace,

    /// The next finish that the optimizer has to examine.
    finish: usize,
    /// The next task for this finish.
    task: Task,
    /// The last finish for which the optimizer tried simple routes.
    tried: usize,
    window: Window,
    /// For some fixes of the time range, the longest distance in meters from
    /// the fix to an earlier one.
    ///
    /// The distances decrease. A fix is missing if a later one has a longer
    /// distance.
    longest_legs: VecDeque<(usize, f64)>,
    /// The earlier fix for the last one of these distances.
    farthest: usize,

    /// The stored results of searches for each fix from [`Window::first`] on.
    ///
    /// The inner index is the number of legs minus 1.
    prefixes: VecDeque<[Prefix; PREFIX_LEGS]>,
    samples: Samples,
    /// The searches in progress, with the active one at the end of the list.
    ///
    /// Each other search waits for the result of the one after it.
    searches: Vec<Search>,
    /// The spans that the searches have to examine, with the next one at the
    /// end of the list.
    spans: Vec<Candidate>,

    /// The longest known route for each variant of [`Turnpoints`].
    longest: [Path; 2],
}

/// One part of the work for a finish.
#[derive(Clone, Copy)]
enum Task {
    AddFinish,
    FindRoute(Turnpoints),
}

/// The limits for the start of a route to one finish.
#[derive(Clone, Copy, Default)]
struct Window {
    /// The first fix in the time range.
    first: usize,
    /// The earliest valid start.
    ///
    /// It is not after the finish, because the finish is also a valid start.
    start: usize,
    /// The highest valid altitude of a start in meters.
    ceiling: i32,
}

/// The result of a search for the longest prefix to one fix.
#[derive(Clone, Copy)]
struct Prefix {
    /// A prefix that was valid for the window of the search.
    path: Path,
    /// The upper bound in meters for all valid prefixes.
    limit: f64,
    /// The earliest valid start for which the bound is correct.
    start: usize,
    /// The highest ceiling for which the bound is correct.
    ceiling: i32,
}

impl Prefix {
    /// A value that is not correct for any window.
    const UNKNOWN: Self = Self {
        path: Path::at(0),
        limit: f64::INFINITY,
        start: usize::MAX,
        ceiling: i32::MIN,
    };
}

/// A search for the longest valid path with a fixed end and number of legs.
struct Search {
    end: usize,
    legs: usize,
    /// The longest known path.
    path: Path,
    /// The length in meters that a path must exceed.
    ///
    /// It is the length of `path`, or the larger minimum length of the search.
    length: f64,
    /// The highest ceiling for which all excluded spans stay excluded.
    ceiling: i32,
    /// The number of spans that belong to the waiting searches.
    first_span: usize,
}

impl Search {
    fn offer(&mut self, path: Path) {
        if path.length > self.length {
            self.length = path.length;
            self.path = path;
        }
    }

    /// Limits the ceiling for which the result of the search is correct.
    fn limit_ceiling(&mut self, ceiling: i32) {
        self.ceiling = self.ceiling.min(ceiling);
    }
}

/// A span and the distance bounds from its endpoints to the end of the search.
#[derive(Clone, Copy)]
struct Candidate {
    span: Span,
    from_first: f64,
    from_last: f64,
}

impl Candidate {
    #[inline(always)]
    fn new(trace: &Trace, span: Span, end: usize) -> Self {
        Self {
            span,
            from_first: trace.max_distance(span.start, end),
            from_last: trace.max_distance(span.last(), end),
        }
    }

    /// Only the two inner endpoints need new bounds.
    #[inline(always)]
    fn halves(self, trace: &Trace, end: usize) -> [Self; 2] {
        let [left, right] = self.span.halves();
        [
            Self {
                span: left,
                from_last: trace.max_distance(left.last(), end),
                ..self
            },
            Self {
                span: right,
                from_first: trace.max_distance(right.start, end),
                ..self
            },
        ]
    }

    /// The distance bound is convex, so its maximum over a straight line is
    /// at one of the ends.
    fn max_distance(self, trace: &Trace) -> f64 {
        self.from_first.max(self.from_last) + trace.slope() * trace.deviation(self.span)
    }
}

/// The result of the examination of a span.
enum Verdict {
    Excluded,
    Split,
}

/// A prefix that a search needs before it can examine a span.
struct MissingPrefix {
    end: usize,
    /// The length in meters that the prefix must exceed.
    length: f64,
}

impl SpeedRoutes {
    /// The results for routes that are not in `selected` are not correct.
    pub fn new(selected: RouteSet) -> Self {
        Self {
            selected,
            trace: Trace::new(),
            finish: 0,
            task: Task::AddFinish,
            tried: 0,
            window: Window::default(),
            longest_legs: VecDeque::new(),
            farthest: 0,
            prefixes: VecDeque::new(),
            samples: Samples::default(),
            searches: Vec::new(),
            spans: Vec::new(),
            longest: [Path::at(0); 2],
        }
    }

    /// Adds the next fix. It must not be older than the previous one.
    ///
    /// [`Self::step()`] does the searches.
    pub fn push(&mut self, fix: Fix) {
        let slope = self.trace.slope();
        self.trace.push(fix);
        if self.trace.slope() != slope {
            // The charges are too low for searches that use the new fix.
            self.samples.clear();
        }
    }

    /// Returns `true` if the calculation is complete for all fixes.
    pub fn is_final(&self) -> bool {
        self.finish == self.trace.len() && self.searches.is_empty()
    }

    /// Returns the length in meters and the fixes of the longest known route.
    ///
    /// Also before the calculation is complete, the route obeys all rules, and
    /// a route with more permitted turnpoints is not shorter. If the route has
    /// fewer turnpoints than permitted, some fixes occur more than one time.
    /// There must be at least one fix.
    pub fn longest(&self, turnpoints: Turnpoints) -> (f64, impl Iterator<Item = usize>) {
        let path = &self.longest[turnpoints as usize];
        (path.length, path.fixes(turnpoints.legs()))
    }

    /// Does one small part of the calculation.
    ///
    /// The calculation must not be [final](Self::is_final).
    pub fn step(&mut self) {
        if let Some(search) = self.searches.pop() {
            self.continue_search(search);
            return;
        }
        match self.task {
            Task::AddFinish if self.tried + TRY_INTERVAL < self.trace.len() => {
                self.tried += TRY_INTERVAL;
                self.try_routes(self.tried);
            }
            Task::AddFinish => self.add_finish(),
            Task::FindRoute(turnpoints) => self.find_route(turnpoints),
        }
    }

    /// Moves the window to the next finish.
    fn add_finish(&mut self) {
        let finish = self.finish;
        self.tried = self.tried.max(finish);

        let Window { mut first, .. } = self.window;
        let earliest_time = self.earliest_time(finish);
        while self.trace.time(first) < earliest_time {
            self.prefixes.pop_front();
            first += 1;
        }
        self.prefixes.push_back([Prefix::UNKNOWN; PREFIX_LEGS]);
        let ceiling = self.trace.altitude(finish);
        self.window = Window {
            first,
            start: self.trace.first_valid_start(first, finish, ceiling),
            ceiling,
        };
        self.add_longest_leg();
        self.task = Task::FindRoute(Turnpoints::Two);
    }

    /// Returns the time of the earliest start for a finish.
    fn earliest_time(&self, finish: usize) -> i32 {
        let time = self.trace.time(finish);
        time.saturating_sub(MAX_SPEED_DURATION)
    }

    /// Finds the longest distance from the finish to an earlier fix in the time
    /// range.
    ///
    /// The result can be [`LEG_TOLERANCE`] too short.
    fn add_longest_leg(&mut self) {
        let (first, finish) = (self.window.first, self.finish);
        self.farthest = self.farthest.max(first);
        let mut longest = self.trace.max_distance(self.farthest, finish);

        // No search is active, so the list of spans is empty.
        self.spans
            .extend(Span::cover(finish).map(|span| Candidate::new(&self.trace, span, finish)));
        while let Some(candidate) = self.spans.pop() {
            let span = candidate.span;
            if span.last() < first {
                continue;
            }
            if span.start >= first {
                let bound = candidate.max_distance(&self.trace);
                if bound <= longest + LEG_TOLERANCE {
                    continue;
                }
                if span.len == 1 {
                    longest = bound;
                    self.farthest = span.start;
                    continue;
                }
            }
            self.spans.extend(candidate.halves(&self.trace, finish));
        }

        let legs = &mut self.longest_legs;
        while legs.back().is_some_and(|leg| leg.1 <= longest) {
            legs.pop_back();
        }
        legs.push_back((finish, longest));
        while legs.front().is_some_and(|leg| leg.0 <= first) {
            legs.pop_front();
        }
    }

    /// Starts the search for a route to the finish, if its number of turnpoints
    /// is selected and if a route to it can be longer than the longest known
    /// one.
    fn find_route(&mut self, turnpoints: Turnpoints) {
        let (finish, start, legs) = (self.finish, self.window.start, turnpoints.legs());
        let known = self.longest[turnpoints as usize];
        let longest_leg = self.longest_legs.front().map_or(0., |leg| leg.1);
        let track = self.trace.track(start, finish);
        let can_be_longer = track.min(legs as f64 * longest_leg) > known.length + FINISH_TOLERANCE;
        if can_be_longer && self.selected.contains(turnpoints.route()) {
            if !self.samples.prepare(&self.trace, start, finish) {
                return;
            }
            self.start_search(finish, legs, known.length + MIN_GAIN, known);
        }
        self.task = match turnpoints {
            Turnpoints::Two => Task::FindRoute(Turnpoints::Three),
            Turnpoints::Three => {
                self.finish += 1;
                Task::AddFinish
            }
        };
    }

    /// Looks for a longer route to a later finish with few possible turnpoints.
    ///
    /// A dynamic program finds the longest route through some fixes with equal
    /// distances by index.
    fn try_routes(&mut self, finish: usize) {
        const INTERVALS: usize = 32;

        let earliest_time = self.earliest_time(finish);
        let fixes = &self.trace.fixes()[..finish];
        let first = fixes.partition_point(|fix| fix.time() < earliest_time);
        let ceiling = self.trace.altitude(finish);
        let fixes: [_; INTERVALS + 1] =
            std::array::from_fn(|i| first + (finish - first) * i / INTERVALS);

        let mut no_path = Path::at(0);
        no_path.length = f64::NEG_INFINITY;
        let mut paths = [[no_path; PREFIX_LEGS + 2]; INTERVALS + 1];
        for (i, &fix) in fixes.iter().enumerate() {
            if self.trace.altitude(fix) <= ceiling {
                paths[i][0] = Path::at(fix);
            }
            for j in 0..=i {
                let distance = self.trace.max_distance(fixes[j], fix);
                for legs in 0..=PREFIX_LEGS {
                    let path = paths[j][legs].extend(legs, fix, distance);
                    if path.length > paths[i][legs + 1].length {
                        paths[i][legs + 1] = path;
                    }
                }
            }
        }
        for turnpoints in [Turnpoints::Two, Turnpoints::Three] {
            self.offer(turnpoints, paths[INTERVALS][turnpoints.legs()]);
        }
    }

    /// Stores a valid route if it is longer than the longest known one.
    ///
    /// The length of the path can be an upper bound.
    fn offer(&mut self, turnpoints: Turnpoints, path: Path) {
        if path.length <= self.longest[turnpoints as usize].length {
            return;
        }
        let legs = turnpoints.legs();
        let fixes: Vec<_> = path.fixes(legs).collect();
        let mut path = self.trace.connect(&fixes, Trace::cached_distance);
        let [two, three] = &mut self.longest;
        if turnpoints == Turnpoints::Two && path.length > two.length {
            *two = path;
            path = path.extend(legs, fixes[legs], 0.);
        }
        if path.length > three.length {
            *three = path;
        }
    }

    /// Starts a search for a path that is longer than `length` meters.
    ///
    /// `similar` is any path with the same number of legs. It should have
    /// similar turnpoints.
    fn start_search(&mut self, end: usize, legs: usize, length: f64, similar: Path) {
        let path = self.with_valid_start(similar, legs, end);
        let first_span = self.spans.len();
        self.spans.extend(
            Span::cover_from(self.window.start, end)
                .map(|span| Candidate::new(&self.trace, span, end)),
        );
        // The search examines the latest span first.
        self.spans[first_span..].reverse();
        self.searches.push(Search {
            end,
            legs,
            path,
            length: path.length.max(length),
            ceiling: i32::MAX,
            first_span,
        });
    }

    /// Changes a path so that it ends at `end` and is valid.
    ///
    /// The length is an [estimate](Trace::estimate()).
    fn with_valid_start(&mut self, path: Path, legs: usize, end: usize) -> Path {
        let start = self.window.start;
        let mut fixes = [end; PREFIX_LEGS + 2];
        for (fix, known) in fixes.iter_mut().zip(path.fixes(legs - 1)) {
            *fix = known.clamp(start, end);
        }
        let first_leg = |start| self.trace.max_distance(start, fixes[1]);
        if !self.is_valid_start(fixes[0]) || first_leg(start) > first_leg(fixes[0]) {
            fixes[0] = start;
        }
        self.trace.connect(&fixes[..=legs], |trace, a, b| {
            trace.estimate(a, b, trace.max_distance(a, b))
        })
    }

    fn is_valid_start(&self, start: usize) -> bool {
        start >= self.window.start && self.trace.altitude(start) <= self.window.ceiling
    }

    /// Examines the next spans of the active search.
    fn continue_search(&mut self, mut search: Search) {
        for _ in 0..SPANS_PER_STEP {
            let has_span = self.spans.len() > search.first_span;
            let Some(candidate) = self.spans.pop_if(|_| has_span) else {
                self.finish_search(&search);
                return;
            };
            match self.examine(candidate, &mut search) {
                Ok(Verdict::Excluded) => {}
                Ok(Verdict::Split) => self.spans.extend(candidate.halves(&self.trace, search.end)),
                Err(MissingPrefix { end, length }) => {
                    // The search examines the span again when it has the prefix.
                    let legs = search.legs - 1;
                    self.spans.push(candidate);
                    self.searches.push(search);
                    self.start_search(end, legs, length, self.prefix(end, legs).path);
                    return;
                }
            }
        }
        self.searches.push(search);
    }

    /// Stores the result of a search.
    ///
    /// The first search in the list is for a route, and all others are for
    /// prefixes.
    fn finish_search(&mut self, search: &Search) {
        if self.searches.is_empty() {
            let turnpoints = if search.legs == Turnpoints::Two.legs() {
                Turnpoints::Two
            } else {
                Turnpoints::Three
            };
            self.offer(turnpoints, search.path);
            return;
        }
        let prefixes = &mut self.prefixes[search.end - self.window.first];
        prefixes[search.legs - 1] = Prefix {
            path: search.path,
            limit: search.length,
            start: self.window.start,
            ceiling: search.ceiling,
        };
    }

    /// Decides if a path of the search with the last turnpoint in the span can
    /// be long enough.
    ///
    /// The span has no fix before the first valid start of the window.
    fn examine(
        &mut self,
        candidate: Candidate,
        search: &mut Search,
    ) -> Result<Verdict, MissingPrefix> {
        let start = self.window.start;
        // The prefix and a detour along the track to the last fix of the span
        // are not longer than the track to this fix.
        let track = self.trace.track(start, candidate.span.last());
        if track + candidate.from_last <= search.length + SEARCH_TOLERANCE[search.legs] {
            return Ok(Verdict::Excluded);
        }
        if search.legs == 1 {
            return Ok(self.examine_starts(candidate, search));
        }
        self.examine_turnpoints(candidate, search)
    }

    /// Examines a span of starts for a search with one leg.
    fn examine_starts(&mut self, candidate: Candidate, search: &mut Search) -> Verdict {
        let span = candidate.span;
        let bound = candidate.max_distance(&self.trace);
        if bound <= search.length + SEARCH_TOLERANCE[1] {
            return Verdict::Excluded;
        }
        let lowest = self.trace.lowest_altitude(span);
        if lowest > self.window.ceiling {
            search.limit_ceiling(lowest - 1);
            return Verdict::Excluded;
        }
        if span.len > 1 {
            return Verdict::Split;
        }
        let distance = self
            .trace
            .estimate(span.start, search.end, candidate.from_last);
        search.offer(Path::at(span.start).extend(0, search.end, distance));
        Verdict::Excluded
    }

    /// Examines a span of turnpoints for a search with two or more legs.
    ///
    /// Let a and b be the first and the last fix of the span, j a turnpoint
    /// from a to b, and q the end of the search. P(i) is the length of the
    /// longest valid prefix to the fix i. The *width* is the length of the track
    /// from a to b. `from_b` is the distance bound from b to q.
    ///
    /// # Detour
    ///
    /// Two bounds use only the track:
    ///
    /// - Move all fixes of the prefix after a back to a. This shortens it by at
    ///   most the track from a to j. The last leg is at most the track from j
    ///   to b plus the distance from b to q. Thus the path is not longer than
    ///   `P(a) + width + d(b, q)`.
    /// - Move j forward to b. In the same way, the path is not longer than
    ///   `P(b) + width + d(a, q)`.
    ///
    /// The first change can move the start to a, which can be above the
    /// ceiling. The moved prefix then has no length. A valid prefix to a is not
    /// shorter, and it exists because a is not before the earliest valid start.
    ///
    /// # Interpolation
    ///
    /// The other bound compares the path with two others. Let x be the fix
    /// before j on the path.
    ///
    /// If x is before a, the same path to x can continue to a or to b instead of
    /// j. The position of j is close to a point at a fraction t of the line from
    /// a to b:
    ///
    /// - The distance bound is convex. For each of the legs from x to j and from
    ///   j to q, it is thus at most the linear interpolation at t between the
    ///   bounds for a and for b, plus the [deviation](Trace::deviation())
    ///   multiplied by the [slope](Trace::slope()).
    /// - The bounds from x to a and to b exceed the lengths of these legs by at
    ///   most [`max_excess()`]. P(a) and P(b) are not shorter than the paths
    ///   with these lengths.
    ///
    /// A linear interpolation is not larger than its larger end. Thus the path
    /// is not longer than the larger one of `P(a) + d(a, q)` and
    /// `P(b) + d(b, q)` plus the error for the two deviations and the excess.
    ///
    /// If x is in the span, there are two cases:
    ///
    /// - If x is a turnpoint, move all fixes of the path before j and after a
    ///   back to a. The path is then not longer than a prefix to a with one leg
    ///   less, plus the width, plus `d(b, q)`. This prefix and the leg from a to
    ///   b are not longer than P(b). It is thus sufficient to add the difference
    ///   between the width and the chord from a to b to `P(b) + d(b, q)`.
    /// - If x is the start, the path is not longer than the width plus
    ///   `d(b, q)`. The span must also contain a valid start.
    fn examine_turnpoints(
        &mut self,
        candidate: Candidate,
        search: &mut Search,
    ) -> Result<Verdict, MissingPrefix> {
        let Candidate {
            span,
            from_first: from_a,
            from_last: from_b,
        } = candidate;
        let (trace, legs) = (&self.trace, search.legs - 1);
        let [a, b] = [span.start, span.last()];
        if span.len == 1 {
            self.prefix_limit(span, b, from_b, from_b, search)?;
            return Ok(Verdict::Excluded);
        }

        let tolerance = SEARCH_TOLERANCE[search.legs];
        let width = trace.track(a, b);
        for (fix, distance) in [(a, from_b), (b, from_a)] {
            let prefix = self.prefix(fix, legs);
            if self.has_correct_limit(prefix)
                && prefix.limit + width + distance <= search.length + tolerance
            {
                search.limit_ceiling(prefix.ceiling);
                return Ok(Verdict::Excluded);
            }
        }

        let detour = width + from_b;
        let error = 2. * trace.slope() * trace.deviation(span)
            + max_excess(trace.track(self.window.start, b));
        let prefix = self.prefix_limit(span, a, from_a, detour.min(from_a + error), search)?;
        let target = search.length + tolerance;
        if prefix + detour <= target {
            return Ok(Verdict::Excluded);
        }

        let has_start = legs == 1 && detour > target;
        let lowest = self.trace.lowest_altitude(span);
        if prefix + from_a + error > target || has_start && lowest <= self.window.ceiling {
            return Ok(Verdict::Split);
        }
        let chord = self.trace.position(a).chord(self.trace.position(b));
        let margin = from_b + error.max(width - chord);
        let prefix = self.prefix_limit(span, b, from_b, margin, search)?;
        if prefix + margin > search.length + tolerance {
            return Ok(Verdict::Split);
        }
        if has_start {
            search.limit_ceiling(lowest - 1);
        }
        Ok(Verdict::Excluded)
    }

    /// Returns an upper bound in meters for the valid prefixes to a fix.
    ///
    /// For long spans, only the samples give a bound. For shorter spans,
    /// the bound is either small enough to exclude all paths of the search with
    /// this prefix and a last part of `margin` meters, or it is the length of
    /// the longest prefix. In the second case, this method also offers the path
    /// with this prefix to the search. `bound` is the distance bound from
    /// `fix` to the end of the search.
    fn prefix_limit(
        &mut self,
        span: Span,
        fix: usize,
        bound: f64,
        margin: f64,
        search: &mut Search,
    ) -> Result<f64, MissingPrefix> {
        let legs = search.legs - 1;
        let length = search.length - margin;
        let start = self.window.start;
        let limit = self.samples.upper_bound(&self.trace, start, fix, legs);
        if span.len >= LONG_SPAN || limit <= length {
            return Ok(limit);
        }

        let missing = MissingPrefix { end: fix, length };
        let prefix = *self.prefix(fix, legs);
        if !self.has_correct_limit(&prefix) {
            return Err(missing);
        }
        if prefix.limit > length {
            let path = prefix.path;
            if path.length < prefix.limit || !self.is_valid_start(path.start()) {
                return Err(missing);
            }
            if path.length + bound > search.length {
                let distance = self.trace.estimate(fix, search.end, bound);
                search.offer(path.extend(legs, search.end, distance));
            }
        }
        search.limit_ceiling(prefix.ceiling);
        Ok(prefix.limit)
    }

    fn prefix(&self, end: usize, legs: usize) -> &Prefix {
        &self.prefixes[end - self.window.first][legs - 1]
    }

    /// Returns `true` if the limit of a prefix is correct for the window.
    fn has_correct_limit(&self, prefix: &Prefix) -> bool {
        prefix.start <= self.window.start && prefix.ceiling >= self.window.ceiling
    }
}
