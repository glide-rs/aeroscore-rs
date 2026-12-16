//! The longest free distance routes of a growing flight.
//!
//! A [`Path`] visits fixes in time order. Two consecutive fixes of a path are a
//! *leg*, so a path with n turnpoints has n + 1 legs. A path is a route if it
//! obeys the 1000 m rule. This rule limits the altitude of the start, and the
//! limit depends on the altitude of the finish. See [`rules`].
//!
//! # Dynamic program
//!
//! A *prefix* is a path that a longer path continues. The longest prefix with k
//! legs to fix j is the longest prefix with k - 1 legs to the best earlier fix
//! i, plus the leg from i to j.
//!
//! The *ceiling* is the highest permitted altitude of the start in meters. The
//! finish of a route decides it, so it is the same for all prefixes of the
//! route. A path is *valid* if its start is not above the ceiling.
//!
//! A *search* finds the longest path with a fixed end, a fixed number of legs,
//! and a fixed ceiling or none. It looks for the best last turnpoint and uses
//! the prefixes with one leg less.
//!
//! 1. For each new fix, find the longest prefixes with one to five legs without
//!    a ceiling. The prefix with four legs is also the longest path with three
//!    turnpoints. Another search looks for a path with six legs that is longer
//!    than the longest known route.
//! 2. If such a path with one, four, or six legs is valid, it is the longest
//!    route to this finish. No ceiling can give a longer route.
//! 3. Otherwise, put the finish into the *queue* if a route to it can be longer
//!    than the longest known route.
//! 4. When all new fixes have their prefixes, search for a route to each finish
//!    in the queue, with the ceiling of the finish. If the longest prefix to a
//!    turnpoint is not valid, another search with the same ceiling looks for a
//!    valid one. The first search waits for its result.
//!
//! The queue waits because a later finish can give a longer route. The
//! optimizer can then drop finishes from the queue without a search.
//!
//! # Projections
//!
//! A [`Projection`] finds the longest routes that can finish on the way home. It
//! reads the results of this search, but it does not change them.
//!
//! # Lines
//!
//! The *straight line* is the longest route with one leg between two different
//! fixes. It comes from the same steps as the routes with turnpoints.
//!
//! The *OLC Distance* is the longest path with one leg that starts at the first
//! fix. The 1000 m rule does not apply to it. It needs no search, because step 1
//! measures the distance from the first fix to each new one.
//!
//! # Selection
//!
//! The caller selects the routes with a [`RouteSet`]. The optimizer then finds
//! only the prefixes that these routes need: five for at most five turnpoints,
//! four for at most three, one for the straight line, and none for the OLC
//! Distance. Finishes for other routes do not get into the queue.
//!
//! # Pruning
//!
//! A search examines [`Span`]s of fixes instead of single fixes. For each span,
//! the optimizer stores how far the prefix lengths and the positions of the
//! fixes deviate from a straight line. From this,
//! [`FreeDistance::upper_bound()`] derives an upper bound for all paths of the
//! search with the last turnpoint in the span. [`Span::interpolation_error()`]
//! explains why the bound is correct. If the bound is not larger than the
//! longest known path, the search drops the whole span. Otherwise, the search
//! splits the span and examines the parts, down to single fixes.
//!
//! The [`rows`] give additional bounds for searches with a ceiling. A finish
//! uses a suitable existing row at once. The optimizer prepares a better row
//! only if the finish needs many searches for prefixes.
//!
//! # Accuracy
//!
//! A search drops paths that are at most [`SEARCH_TOLERANCE`] longer than the
//! longest known one. This can occur one time for each leg and one time for a
//! finish in the queue. Thus a route with six legs is at most 2.8 mm shorter
//! than the longest one, plus rounding errors. If several routes are inside
//! this tolerance, the result can be any of them.
//!
//! The straight line has one leg, so it is at most 0.8 mm shorter than the
//! longest one. The OLC Distance uses all distances from the first fix, so it
//! has only rounding errors.
//!
//! # Cost
//!
//! The memory is proportional to the number of fixes n. The time for one new
//! fix is at most proportional to n². The calculation is slow if many routes
//! have almost the same length, because the bounds then exclude few spans.

mod projection;
mod rows;
mod tables;
mod trace;

use crate::path::{MAX_LEGS, Path};
use crate::rules;
use crate::span::Span;
use crate::{Fix, RouteSet};
pub use projection::Projection;
use rows::Rows;
use std::collections::VecDeque;
use trace::Trace;

/// The largest number of legs of a stored prefix.
const PREFIX_LEGS: usize = MAX_LEGS - 1;

/// The ceiling that permits all starts.
const NO_CEILING: i32 = i32::MAX;

/// A length in meters that is less than the length of all paths.
const NO_PATH: f64 = -1.;

/// The possible gain in meters that a search ignores.
///
/// A larger value drops more paths of almost equal length, but the result is
/// less accurate.
const SEARCH_TOLERANCE: f64 = 0.000_4;

/// The length in meters that covers the rounding errors of an upper bound.
const BOUND_PADDING: f64 = 0.000_01;

/// The length in meters that covers the rounding errors of a [track](Trace)
/// length that can exclude a finish.
///
/// It is larger than [`BOUND_PADDING`], because this check can skip a complete
/// search. A larger value only adds some searches.
const TRACK_PADDING: f64 = 0.000_1;

/// The largest difference in meters between a stored path and its bound for
/// which the path counts as the longest one.
const STORED_TOLERANCE: f64 = 0.000_000_01;

/// The difference in meters between the length that a waiting search needs and
/// the length that the search for its prefix must exceed.
///
/// Searches for the next finishes often need a slightly shorter prefix. They
/// can then use the same result.
const SEARCH_OVERLAP: f64 = 0.01;

/// The largest permitted number of turnpoints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Turnpoints {
    Five,
    Three,
    /// The route is the [straight line](self#lines).
    Zero,
}

impl Turnpoints {
    fn legs(self) -> usize {
        match self {
            Self::Five => MAX_LEGS,
            Self::Three => 4,
            Self::Zero => 1,
        }
    }

    pub fn route(self) -> RouteSet {
        match self {
            Self::Five => RouteSet::FREE_5_TURNPOINTS,
            Self::Three => RouteSet::FREE_3_TURNPOINTS,
            Self::Zero => RouteSet::STRAIGHT_LINE,
        }
    }
}

/// Finds the longest routes with at most five and at most three turnpoints, and
/// the longest lines.
pub struct FreeDistance {
    selected: RouteSet,
    trace: Trace,

    /// The fixes before this index have complete prefixes.
    done: usize,
    /// The next task for the fix at index `done`.
    task: Task,
    /// The longest prefixes to each fix with one to [`PREFIX_LEGS`] legs.
    prefixes: Vec<[Prefix; PREFIX_LEGS]>,
    /// The summary of each complete span, at the index [`Span::middle()`].
    ///
    /// A span is complete if all its fixes are before `done`.
    summaries: Vec<Summary>,

    queue: VecDeque<Finish>,
    /// The earliest valid start for the current finish: the first fix that is
    /// not above its ceiling.
    ///
    /// It is not after the finish, because the finish is also a valid start.
    earliest_start: usize,
    /// The searches in progress, with the active one at the end of the list.
    ///
    /// Each other search waits for the result of the one after it.
    searches: Vec<Search>,
    rows: Rows,
    /// The number of further searches for prefixes until the optimizer prepares
    /// a row for the current finish.
    ///
    /// `None` if this row is complete or if no finish from the queue is in
    /// progress.
    searches_before_row: Option<usize>,
    /// Empty vectors that new searches reuse.
    unused: Vec<Vec<Candidate>>,

    /// The longest known route for each variant of [`Turnpoints`].
    ///
    /// The length of the straight line is [`NO_PATH`] until there is a valid
    /// one.
    longest: [Path; 3],
    /// The longest known path with one leg that starts at the first fix.
    olc_distance: Path,
}

/// One part of the work for a new fix.
#[derive(Clone, Copy)]
enum Task {
    AddFix,
    FindPrefix { legs: usize },
    FindRoutes,
    CompleteSpans,
}

/// The longest prefix to one fix with a fixed number of legs.
struct Prefix {
    /// The longest path without a ceiling.
    path: Path,
    /// Few prefixes need a search with a ceiling. Keep its result out of the
    /// array that every search reads for the unrestricted lengths.
    restriction: Option<Box<Restriction>>,
}

impl From<Path> for Prefix {
    fn from(path: Path) -> Self {
        Self {
            path,
            restriction: None,
        }
    }
}

impl Prefix {
    fn restriction(&self) -> Restriction {
        self.restriction.as_deref().copied().unwrap_or_default()
    }
}

#[derive(Clone, Copy, Default)]
struct Restriction {
    /// The result of the last search with a ceiling that found a path.
    path: Option<Path>,
    reduction: Reduction,
}

/// A lower bound for the length that prefixes lose because of a ceiling.
///
/// It applies to one fix or to all fixes of a span. It is correct within the
/// tolerance of the searches, see [`FreeDistance::upper_bound()`].
#[derive(Clone, Copy, Default)]
struct Reduction {
    /// The reduction is valid for this ceiling and for all lower ones, because
    /// a lower ceiling only removes starts.
    ceiling: i32,
    /// The difference to the longest path without a ceiling in meters.
    loss: f64,
}

impl Reduction {
    fn loss(self, ceiling: i32) -> f64 {
        if ceiling <= self.ceiling {
            self.loss
        } else {
            0.
        }
    }

    /// Returns a reduction that is valid for both groups of prefixes.
    fn combine(self, other: Self) -> Self {
        Self {
            ceiling: self.ceiling.min(other.ceiling),
            loss: self.loss.min(other.loss),
        }
    }
}

/// The properties of all fixes in a span that a bound needs.
#[derive(Clone, Copy, Default)]
struct Summary {
    /// The lowest altitude in meters.
    lowest: i32,
    /// The [interpolation errors](Span::interpolation_error()) in meters.
    ///
    /// The index is the number of legs.
    error: [f64; MAX_LEGS],
    /// The combined reductions of all fixes.
    ///
    /// The index is the number of legs minus 1.
    reductions: [Reduction; PREFIX_LEGS],
}

/// A finish that needs a search with a ceiling.
struct Finish {
    fix: usize,
    turnpoints: Turnpoints,
    /// The upper bound in meters for routes to this finish.
    limit: f64,
}

/// A span that a search has to examine.
struct Candidate {
    span: Span,
    /// The upper bound in meters for all paths of the search with the last
    /// turnpoint in the span.
    bound: f64,
}

/// A search for the longest path with a fixed end, number of legs, and ceiling.
struct Search {
    end: usize,
    legs: usize,
    ceiling: i32,
    /// The length in meters that a path must exceed.
    length: f64,
    path: Option<Path>,
    /// The distance in meters from `end` to the end of the waiting search.
    next_leg: f64,
    /// The spans that the search has to examine, with the next one at the end
    /// of the list.
    ///
    /// At first, this is the one with the largest bound. Later, a split into
    /// halves adds the better half last, so the search goes deeper into this
    /// half first. A split into single fixes adds them in time order.
    candidates: Vec<Candidate>,
}

impl Search {
    fn offer(&mut self, path: Path) {
        if path.length > self.length {
            self.length = path.length;
            self.path = Some(path);
        }
    }
}

impl FreeDistance {
    /// The results for routes that are not in `selected` are not correct.
    pub fn new(selected: RouteSet) -> Self {
        let mut no_line = Path::at(0);
        no_line.length = NO_PATH;
        Self {
            selected,
            trace: Trace::new(),
            done: 0,
            task: Task::AddFix,
            prefixes: Vec::new(),
            summaries: Vec::new(),
            queue: VecDeque::new(),
            earliest_start: 0,
            searches: Vec::new(),
            rows: Rows::default(),
            searches_before_row: None,
            unused: Vec::new(),
            longest: [Path::at(0), Path::at(0), no_line],
            olc_distance: Path::at(0),
        }
    }

    /// Adds the next fix.
    ///
    /// [`Self::step()`] does the searches.
    pub fn push(&mut self, fix: Fix) {
        let slope = self.trace.slope();
        self.trace.push(fix);
        if self.trace.slope() != slope {
            // The stored errors and rows are too low for searches that use the
            // new fix. The bounds in active searches stay correct, because
            // these searches use only earlier fixes.
            self.update_interpolation_errors();
            self.rows.clear();
        }
    }

    /// Returns `true` if the calculation is complete for all fixes.
    pub fn is_final(&self) -> bool {
        self.done == self.trace.len() && self.queue.is_empty()
    }

    /// Returns the length in meters and the fixes of the longest known route.
    ///
    /// Also before the calculation is complete, the route obeys all rules. If
    /// it has fewer turnpoints than permitted, some fixes occur more than one
    /// time. There must be at least one fix.
    pub fn longest(&self, turnpoints: Turnpoints) -> (f64, impl Iterator<Item = usize>) {
        let path = &self.longest[turnpoints as usize];
        (path.length, path.fixes(turnpoints.legs()))
    }

    /// Returns the length in meters, the start, and the finish of the longest
    /// known straight line.
    ///
    /// The line obeys the 1000 m rule, and the start and the finish are
    /// different fixes, also before the calculation is complete.
    pub fn straight_line(&self) -> Option<(f64, [usize; 2])> {
        let line = self.longest[Turnpoints::Zero as usize];
        (line.length > NO_PATH).then(|| (line.length, [line.start(), line.second()]))
    }

    /// Returns the length in meters, the start, and the finish of the longest
    /// known line from the first fix.
    ///
    /// There must be at least one fix.
    pub fn olc_distance(&self) -> (f64, [usize; 2]) {
        let line = self.olc_distance;
        (line.length, [line.start(), line.second()])
    }

    /// Does one small part of the calculation.
    ///
    /// A call in the final state has no effect.
    pub fn step(&mut self) {
        if self.searches_before_row == Some(0) {
            self.prepare_row();
        } else if let Some(search) = self.searches.last_mut() {
            match search.candidates.pop() {
                Some(candidate) => self.examine(candidate),
                None => self.finish_search(),
            }
        } else if self.done < self.trace.len() {
            self.process_fix(self.done);
        } else {
            self.process_queue();
        }
    }

    fn process_fix(&mut self, fix: usize) {
        self.task = match self.task {
            Task::AddFix => {
                if self.add_fix(fix) && self.prefix_legs() > 0 {
                    Task::FindPrefix { legs: 1 }
                } else {
                    Task::CompleteSpans
                }
            }
            Task::FindPrefix { legs } => {
                self.start_search(fix, legs, NO_CEILING, NO_PATH);
                if legs < self.prefix_legs() {
                    Task::FindPrefix { legs: legs + 1 }
                } else {
                    Task::FindRoutes
                }
            }
            Task::FindRoutes => {
                for turnpoints in [Turnpoints::Zero, Turnpoints::Three] {
                    let path = self.prefix(fix, turnpoints.legs()).path;
                    self.consider(fix, turnpoints, path);
                }
                if self.selected.contains(RouteSet::FREE_5_TURNPOINTS) {
                    let length = self.longest[Turnpoints::Five as usize].length;
                    self.start_search(fix, MAX_LEGS, NO_CEILING, length);
                }
                Task::CompleteSpans
            }
            Task::CompleteSpans => {
                self.done += 1;
                for span in Span::containing(fix, self.done) {
                    self.summaries[span.middle()] = self.summarize(span);
                }
                Task::AddFix
            }
        };
    }

    /// Returns the largest number of legs of the prefixes that the selected
    /// routes need.
    fn prefix_legs(&self) -> usize {
        if self.selected.contains(RouteSet::FREE_5_TURNPOINTS) {
            PREFIX_LEGS
        } else if self.selected.contains(RouteSet::FREE_3_TURNPOINTS) {
            Turnpoints::Three.legs()
        } else if self.selected.contains(RouteSet::STRAIGHT_LINE) {
            1
        } else {
            0
        }
    }

    /// Starts the work for a fix.
    ///
    /// Returns `false` if the track to the fix is at most [`SEARCH_TOLERANCE`]
    /// longer than the direct path. The direct path is then the longest one
    /// within this tolerance.
    fn add_fix(&mut self, fix: usize) -> bool {
        let ceiling = rules::max_start_altitude(self.trace.altitude(fix));
        self.earliest_start = self.trace.first_valid_start(ceiling);

        let direct = self.trace.cached_distance(0, fix);
        let prefix = |i| Path::at(0).extend(i, fix, direct).into();
        self.prefixes.push(std::array::from_fn(prefix));
        self.summaries.push(Summary::default());

        if fix > 0 {
            let line = self.prefix(fix, 1).path;
            if line.length > self.olc_distance.length {
                self.olc_distance = line;
            }
        }

        // A part of the track exceeds its direct distance by at most as much as
        // the complete track. Thus the direct path from each start is within
        // the tolerance.
        if self.trace.track(0, fix) > direct + SEARCH_TOLERANCE {
            return true;
        }
        let start = self.earliest_start;
        let distance = self.trace.cached_distance(start, fix);
        for turnpoints in [Turnpoints::Zero, Turnpoints::Three, Turnpoints::Five] {
            let path = Path::at(start).extend(turnpoints.legs() - 1, fix, distance);
            self.consider(fix, turnpoints, path);
        }
        false
    }

    /// Stores the longest path to a finish if it is valid and if its number of
    /// turnpoints is selected.
    ///
    /// Otherwise, adds the finish to the queue if a route to it can be longer
    /// than the longest known one.
    fn consider(&mut self, finish: usize, turnpoints: Turnpoints, path: Path) {
        let known = self.longest[turnpoints as usize].length;
        if path.length <= known || !self.selected.contains(turnpoints.route()) {
            return;
        }
        let ceiling = rules::max_start_altitude(self.trace.altitude(finish));
        if self.is_valid(&path, ceiling) {
            self.improve(turnpoints, path);
            return;
        }

        // A route to this finish does not begin before the earliest valid
        // start, and it is not longer than the track from there to the finish.
        let track = self.trace.track(self.earliest_start, finish) + TRACK_PADDING;
        let limit = path.length.min(track);
        if limit > known {
            self.queue.push_back(Finish {
                fix: finish,
                turnpoints,
                limit,
            });
            if let Some(path) = self.with_valid_start(path) {
                self.improve(turnpoints, path);
            }
        }
    }

    /// Stores a route if it is longer than the longest known one.
    fn improve(&mut self, turnpoints: Turnpoints, path: Path) {
        let [five, three, straight_line] = &mut self.longest;
        if turnpoints == Turnpoints::Zero {
            if path.length > straight_line.length && path.start() != path.second() {
                *straight_line = path;
            }
            return;
        }
        if turnpoints == Turnpoints::Three && path.length > three.length {
            *three = path;
        }
        if path.length > five.length {
            *five = path.pad(turnpoints.legs());
        }
    }

    fn process_queue(&mut self) {
        let Some(finish) = self.queue.front() else {
            return;
        };
        let (fix, legs) = (finish.fix, finish.turnpoints.legs());
        let known = self.longest[finish.turnpoints as usize].length;
        if finish.limit <= known + SEARCH_TOLERANCE {
            self.queue.pop_front();
            return;
        }
        let ceiling = rules::max_start_altitude(self.trace.altitude(fix));
        self.earliest_start = self.trace.first_valid_start(ceiling);
        self.rows.select(self.earliest_start, ceiling);
        self.searches_before_row = Some(self.rows.tuning.searches);
        self.start_search(fix, legs, ceiling, known);
    }

    /// Adds one sample to the row for the current finish, or detects that the
    /// row is complete.
    fn prepare_row(&mut self) {
        let is_complete = self.searches.first().is_none_or(|search| {
            let (finish, ceiling) = (search.end, search.ceiling);
            self.rows
                .prepare(&self.trace, self.earliest_start, finish, ceiling)
        });
        if is_complete {
            self.searches_before_row = None;
        }
    }

    fn start_search(&mut self, end: usize, legs: usize, ceiling: i32, length: f64) {
        let search = self.new_search(end, legs, ceiling, length, 0.);
        self.searches.push(search);
    }

    /// Prepares a search for a path with `legs` legs that ends at `end` and is
    /// longer than `length`.
    fn new_search(
        &mut self,
        end: usize,
        legs: usize,
        ceiling: i32,
        length: f64,
        next_leg: f64,
    ) -> Search {
        let mut search = Search {
            end,
            legs,
            ceiling,
            length,
            path: None,
            next_leg,
            candidates: self.unused.pop().unwrap_or_default(),
        };

        // A search drops more spans if it already knows a long path when it
        // begins.
        if self.trace.altitude(end) <= ceiling {
            search.offer(Path::at(end));
        }
        if legs <= PREFIX_LEGS && ceiling != NO_CEILING {
            let prefix = self.prefix(end, legs);
            if let Some(path) = prefix.restriction().path
                && self.is_valid(&path, ceiling)
            {
                search.offer(path);
            }
            if let Some(path) = self.with_valid_start(prefix.path) {
                search.offer(path);
            }
        }
        // The last turnpoint is often the same as in the longest known route
        // with six legs, or as in the prefix to the previous fix.
        let similar = if legs > PREFIX_LEGS {
            Some(self.longest[Turnpoints::Five as usize])
        } else {
            end.checked_sub(1).map(|i| self.prefix(i, legs).path)
        };
        if let Some(turnpoint) = similar.map(|path| path.last_turnpoint(legs))
            && turnpoint <= end
        {
            let path = self.path(turnpoint, legs - 1);
            if self.is_valid(&path, ceiling) {
                let distance = self.trace.cached_distance(turnpoint, end);
                search.offer(path.extend(legs - 1, end, distance));
            }
        }

        for span in Span::cover(end) {
            let bound = self.upper_bound(span, &search);
            if bound > search.length {
                search.candidates.push(Candidate { span, bound });
            }
        }
        let candidates = &mut search.candidates;
        candidates.sort_unstable_by(|a, b| a.bound.total_cmp(&b.bound));
        search
    }

    /// Looks for the last turnpoint of the active search in a candidate.
    fn examine(&mut self, Candidate { span, bound }: Candidate) {
        let mut search = self.searches.pop().expect("a search is active");
        let mut prefix_search = None;
        if bound > search.length + SEARCH_TOLERANCE {
            if span.len == 1 {
                prefix_search = self.examine_fix(span.start, &mut search);
            } else if !self.is_excluded_by_track(span, &search) {
                self.split(span, &mut search);
            }
        }
        self.searches.push(search);
        self.searches.extend(prefix_search);
    }

    /// Returns `true` if the length of the track shows that no turnpoint in the
    /// span can give a longer path.
    ///
    /// Let a and b be the first and the last fix of the span, j a turnpoint
    /// from a to b, and q the end of the search. There are two bounds for a
    /// path with j. Each one is the sum of the longest valid prefix to a or b,
    /// the track from a to b, and the distance from the other one of these two
    /// fixes to q:
    ///
    /// - Move all fixes of the prefix after a back to a. This shortens it by at
    ///   most the track from a to j. The last leg is at most the track from j
    ///   to b plus the distance from b to q.
    /// - Move j forward to b. This shortens the prefix by at most the track
    ///   from j to b. The last leg is at most the track from a to j plus the
    ///   distance from a to q.
    ///
    /// The first change can move the start to a, which can be above the
    /// ceiling. The moved prefix then has no length. A valid prefix to a is not
    /// shorter, and it exists because a is not before the earliest valid start.
    fn is_excluded_by_track(&self, span: Span, search: &Search) -> bool {
        let legs = search.legs - 1;
        if search.ceiling == NO_CEILING || legs == 0 || span.start < self.earliest_start {
            return false;
        }
        let [a, b] = [span.start, span.last()];
        let track = self.trace.track(a, b) + BOUND_PADDING;
        [(a, b), (b, a)].into_iter().any(|(fix, other)| {
            let prefix = self.prefix(fix, legs);
            let length = prefix.path.length - prefix.restriction().reduction.loss(search.ceiling);
            length + track + self.trace.max_distance(other, search.end) <= search.length
        })
    }

    /// Replaces a span by its parts that can contain a better turnpoint.
    fn split(&mut self, span: Span, search: &mut Search) {
        // The bound of two fixes needs no interpolation: it uses the maximum
        // over both. Thus the halves are not better than the single fixes.
        if span.len == 4 {
            for start in span.start..=span.last() {
                let span = Span { start, len: 1 };
                let bound = self.upper_bound(span, search);
                if bound > search.length + SEARCH_TOLERANCE {
                    search.candidates.push(Candidate { span, bound });
                }
            }
            return;
        }
        let mut halves = span.halves().map(|span| Candidate {
            span,
            bound: self.upper_bound(span, search),
        });
        halves.sort_unstable_by(|a, b| a.bound.total_cmp(&b.bound));
        for half in halves {
            if half.bound > search.length {
                search.candidates.push(half);
            }
        }
    }

    /// Uses a fix as the last turnpoint.
    ///
    /// Returns a search for the prefix if no stored prefix is sufficient.
    fn examine_fix(&mut self, fix: usize, search: &mut Search) -> Option<Search> {
        let legs = search.legs - 1;
        let ceiling = search.ceiling;
        let distance = self.trace.cached_distance(fix, search.end);
        let path = self.path(fix, legs);
        if path.length + distance <= search.length {
            return None;
        }
        if self.is_valid(&path, ceiling) {
            search.offer(path.extend(legs, search.end, distance));
            return None;
        }

        let restriction = self.prefix(fix, legs).restriction();
        let reduction = restriction.reduction;
        let limit = path.length - reduction.loss(ceiling);
        if limit + distance <= search.length {
            return None;
        }
        if let Some(restricted) = restriction.path
            && self.is_valid(&restricted, ceiling)
        {
            search.offer(restricted.extend(legs, search.end, distance));
            if ceiling <= reduction.ceiling && restricted.length >= limit - STORED_TOLERANCE {
                return None;
            }
        }

        // If an earlier search with this ceiling found no prefix above its
        // minimum length, a shorter prefix can be sufficient. The returned
        // search then has no minimum length and finds the longest prefix. This
        // result is sufficient for all further searches with this ceiling.
        let length = if reduction.ceiling == ceiling && reduction.loss > 0. {
            NO_PATH
        } else {
            search.length - distance - SEARCH_OVERLAP
        };
        self.searches_before_row = self.searches_before_row.map(|n| n.saturating_sub(1));
        Some(self.new_search(fix, legs, ceiling, length, distance))
    }

    fn finish_search(&mut self) {
        let Some(search) = self.searches.pop() else {
            return;
        };
        let (end, legs) = (search.end, search.legs);

        if let Some(waiting) = self.searches.last_mut() {
            if let Some(path) = search.path {
                waiting.offer(path.extend(legs, waiting.end, search.next_leg));
            }
            self.restrict_prefix(&search);
        } else if search.ceiling != NO_CEILING {
            self.searches_before_row = None;
            let finish = self.queue.pop_front();
            if let (Some(finish), Some(path)) = (finish, search.path) {
                self.improve(finish.turnpoints, path);
            }
        } else if let Some(path) = search.path {
            if legs <= PREFIX_LEGS {
                self.prefixes[end][legs - 1] = path.into();
            } else {
                self.consider(end, Turnpoints::Five, path);
            }
        }
        self.unused.push(search.candidates);
    }

    /// Stores the result of a search with a ceiling for a prefix.
    ///
    /// The length of the search is an upper bound for the valid prefixes, also
    /// if the search found no path. It is correct within the tolerance of the
    /// searches, see [`Self::upper_bound()`].
    fn restrict_prefix(&mut self, search: &Search) {
        let (end, legs) = (search.end, search.legs);
        let prefix = &mut self.prefixes[end][legs - 1];
        let restriction = prefix.restriction.get_or_insert_default();
        restriction.reduction = Reduction {
            ceiling: search.ceiling,
            loss: prefix.path.length - search.length,
        };
        restriction.path = search.path.or(restriction.path);

        for span in Span::containing(end, self.done) {
            let [a, b] = span.halves().map(|half| self.reduction(half, legs));
            self.summaries[span.middle()].reductions[legs - 1] = a.combine(b);
        }
    }

    /// Returns an upper bound in meters for all paths of a search with the last
    /// turnpoint in the span.
    ///
    /// The result is negative infinity if none of these paths is valid. The
    /// bound uses stored prefixes. A stored prefix with k legs can be shorter
    /// than the longest one by k times [`SEARCH_TOLERANCE`], and the bound does
    /// not include this difference.
    fn upper_bound(&mut self, span: Span, search: &Search) -> f64 {
        let (end, legs, ceiling) = (search.end, search.legs - 1, search.ceiling);
        let start_excluded = span.last() < self.earliest_start
            || (legs == 0 && self.lowest_altitude(span) > ceiling);
        if ceiling != NO_CEILING && start_excluded {
            return f64::NEG_INFINITY;
        }

        let mut via_pair = |first| {
            let [a, b] = self.trace.max_distance_pair(first, end);
            (self.path_length(first, legs) + a).max(self.path_length(first + 1, legs) + b)
        };
        let mut bound = match span.len {
            1 => self.path_length(span.start, legs) + self.trace.max_distance(span.start, end),
            2 => via_pair(span.start),
            _ => {
                let [a, _, c, _] = span.ends();
                let longest = via_pair(a).max(via_pair(c));
                longest + self.summaries[span.middle()].error[legs]
            }
        };
        if ceiling != NO_CEILING && legs > 0 {
            bound -= self.reduction(span, legs).loss(ceiling);
            if bound <= search.length {
                return bound;
            }
            let start = self.earliest_start;
            let row_bound = self.rows.upper_bound(&self.trace, span, legs, end, start);
            bound = bound.min(row_bound);
            // The prefix is not longer than the track from the earliest valid
            // start to the turnpoint. A detour along the track to the last fix
            // of the span does not shorten the last leg.
            let last = span.last();
            let track = self.trace.track(start, last) + BOUND_PADDING;
            bound = bound.min(track + self.trace.max_distance(last, end));
        }
        bound
    }

    fn summarize(&self, span: Span) -> Summary {
        let [left, right] = span.halves();
        Summary {
            lowest: self.lowest_altitude(left).min(self.lowest_altitude(right)),
            error: self.interpolation_error(span),
            reductions: std::array::from_fn(|i| {
                let [a, b] = [left, right].map(|half| self.reduction(half, i + 1));
                a.combine(b)
            }),
        }
    }

    fn interpolation_error(&self, span: Span) -> [f64; MAX_LEGS] {
        span.interpolation_error(
            self.trace.slope(),
            |i| self.trace.position(i),
            |i| std::array::from_fn(|legs| self.path_length(i, legs)),
            |half| self.summaries[half.middle()].error,
        )
    }

    /// Calculates the interpolation errors of all complete spans again for a
    /// new slope limit.
    fn update_interpolation_errors(&mut self) {
        for fix in 1..self.done {
            for span in Span::containing(fix, fix + 1) {
                self.summaries[span.middle()].error = self.interpolation_error(span);
            }
        }
    }

    fn prefix(&self, end: usize, legs: usize) -> &Prefix {
        &self.prefixes[end][legs - 1]
    }

    /// Returns the longest path to a fix without a ceiling.
    fn path(&self, end: usize, legs: usize) -> Path {
        if legs == 0 {
            Path::at(end)
        } else {
            self.prefix(end, legs).path
        }
    }

    fn path_length(&self, end: usize, legs: usize) -> f64 {
        if legs == 0 {
            0.
        } else {
            self.prefix(end, legs).path.length
        }
    }

    fn lowest_altitude(&self, span: Span) -> i32 {
        if span.len == 1 {
            self.trace.altitude(span.start)
        } else {
            self.summaries[span.middle()].lowest
        }
    }

    fn reduction(&self, span: Span, legs: usize) -> Reduction {
        if span.len == 1 {
            self.prefix(span.start, legs).restriction().reduction
        } else {
            self.summaries[span.middle()].reductions[legs - 1]
        }
    }

    fn is_valid(&self, path: &Path, ceiling: i32) -> bool {
        self.trace.altitude(path.start()) <= ceiling
    }

    /// Moves the start of a path to the earliest valid start.
    ///
    /// Returns `None` if this start is after the second fix of the path.
    fn with_valid_start(&mut self, path: Path) -> Option<Path> {
        let start = self.earliest_start;
        let next = path.second();
        (start <= next).then(|| {
            let change = self.trace.cached_distance(start, next)
                - self.trace.cached_distance(path.start(), next);
            path.with_start(start, change)
        })
    }
}

#[cfg(test)]
mod tests;
