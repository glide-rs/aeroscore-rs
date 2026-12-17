//! The longest free distance routes that can finish on the way home.
//!
//! The way home is a [`GlidePath`]. A *projected route* has recorded fixes as
//! its start and its turnpoints. Its finish is a recorded fix or any point of
//! the way home. The 1000 m rule applies to the altitude at the finish.
//!
//! # Turnpoints on the way home
//!
//! They cannot give a longer route, because the way is straight:
//!
//! - If a route has recorded turnpoints and then some on the way, the last fix
//!   can replace the first one on the way, and the others can be removed. By the
//!   triangle inequality, the route does not become shorter.
//! - If a route is completely on the way, it is not longer than the line from
//!   the last fix to the last point that this start permits.
//!
//! # Levels
//!
//! The altitude of the finish gives the [ceiling](super) for the start. On a
//! part of the way with the same ceiling, the last point or the last fix is the
//! best finish for all routes, because the distance is convex, see
//! [`GlidePath`]. Routes to the last fix are not longer than the known real
//! routes.
//!
//! The way has too many altitudes to search all of them. The search thus uses
//! *levels*: all multiples of [`LEVEL_INTERVAL`], and the arrival altitude. Each
//! level has one finish, which is the last point that is not below the level.
//! The ceilings of the levels do not depend on the position of the glider, the
//! home, or the glide ratio. So the [`Tables`] for these ceilings stay correct
//! during the complete flight, also if the plan changes.
//!
//! 1. For each level, look for the last turnpoint of a longer route with the
//!    prefixes without a ceiling. Most levels cannot have one, or the route that
//!    this step finds is already valid.
//! 2. Otherwise, look for the last turnpoint with the valid prefixes for this
//!    ceiling. For a finish at home, a [sparse table](super::tables::sparse)
//!    can find these prefixes on demand. A complete table finds them for all
//!    fixes.
//! 3. For each longer route, [choose the start and the
//!    finish](Search::improve_start()) again for the same turnpoints. A lower
//!    start permits a finish that is closer to home. This finds most of the
//!    routes that finish between two levels, or directly before the descent.
//!
//! # Interruptions and changes
//!
//! A new fix or a new plan restarts the search, but the tables keep their
//! entries. The new search begins with the turnpoints of the latest best routes.
//!
//! # Accuracy
//!
//! Each route has its exact length, so errors can only hide a longer route. Let
//! the longest route to the finish of a level have the length L. One of these
//! cases applies:
//!
//! - Step 1 or 2 drops the last turnpoint of this route. Then the best known
//!   route is at least as long as L minus [`SCREEN_TOLERANCE`] or minus
//!   [`SEARCH_TOLERANCE`] and the 0.46 m that the table can lose. This is at
//!   most 0.81 m.
//! - Step 2 uses the last turnpoint. The table can lose 0.46 m, and its length
//!   can be 0.41 m longer than the path. The route is thus at most 0.87 m
//!   shorter than L.
//!
//! These bounds use the errors of a [complete table](super::tables). A sparse
//! table can lose at most 0.005 m over five legs and returns the exact length
//! of its path. Both searches compare against actual routes, so the errors do
//! not add up when the search switches tables or a new fix arrives.

use super::tables::sparse::{FullTable, Sparse};
use super::tables::{Table, Tables};
use super::{BOUND_PADDING, FreeDistance, TRACK_PADDING, Trace, Turnpoints};
use crate::geodesic::{FAR_SLOPE, NEAR_LIMIT, Position};
use crate::glide_path::{Finish, GlidePath};
use crate::path::Path;
use crate::span::Span;
use crate::{FinalGlide, RouteSet, rules};

/// The difference between two levels in meters.
///
/// A smaller interval finds more of the routes that finish between two levels,
/// but each level needs more time and can need another table.
const LEVEL_INTERVAL: i32 = 100;

/// The possible gain in meters that the search without a ceiling ignores.
const SCREEN_TOLERANCE: f64 = 0.8;

/// The possible gain in meters that the search in a table ignores.
const SEARCH_TOLERANCE: f64 = 0.35;

/// The possible gain in meters that the search for a better start ignores.
const START_TOLERANCE: f64 = 0.5;

/// Switch to a complete table if many spans survive the bounds.
const SPANS_PER_LEVEL: usize = 1 << 21;
/// Limit the work between two calls of the caller's interruption check.
const SPANS_PER_STEP: usize = 1 << 15;

/// Finds the longest projected routes with at most five and at most three
/// turnpoints.
#[derive(Default)]
pub struct Projection {
    tables: Tables,
    /// The limit for the slope of the distance bound that the tables use.
    slope: f64,
    search: Option<Search>,
}

/// A search for one plan and one number of fixes.
struct Search {
    glide: FinalGlide,
    path: GlidePath,
    /// Last turnpoint, distance along this glide, and length of the last leg.
    /// Both routes often use the same leg, even with different starts.
    last_leg: Option<(usize, f64, f64)>,
    /// The last finish permitted by the start of a candidate.
    last_finish: Option<Finish>,
    /// The number of recorded fixes.
    fixes: usize,
    task: Task,
    /// The longest projected route for each variant of [`Turnpoints`].
    ///
    /// The real route can be longer.
    longest: [Option<ProjectedPath>; 2],
}

/// The next part of the work for a [`Search`].
enum Task {
    ImproveStarts,
    /// Examines the next level below this altitude.
    ///
    /// `None` for the highest level.
    NextLevel(Option<i32>),
    SearchTable(Level),
    Done,
}

/// A level that the prefixes without a ceiling cannot decide.
struct Level {
    altitude: i32,
    earliest_start: usize,
    finish: Finish,
    /// The position of the finish.
    goal: Position,
    /// The numbers of turnpoints that need a search in the table.
    undecided: Vec<Turnpoints>,
    /// Unexamined last turnpoints for the first route in `undecided`.
    spans: Vec<Span>,
    /// Number of spans the sparse search can still examine at this level.
    remaining: usize,
}

/// A route that finishes on the way home.
#[derive(Clone, Copy)]
struct ProjectedPath {
    /// The length of the complete route in meters.
    length: f64,
    /// Exact distance from the last turnpoint to the finish in meters.
    last_leg: f64,
    /// The path to the last turnpoint.
    turnpoints: Path,
    finish: Finish,
}

impl Level {
    /// Returns the track bound in meters, or `None` if the span cannot
    /// improve any route. Each pair gives the number of legs before the last
    /// one and the length that the complete route must exceed.
    #[inline]
    fn track_bound<const N: usize>(
        &self,
        free: &FreeDistance,
        span: Span,
        limits: [(usize, f64); N],
    ) -> Option<f64> {
        let last = span.last();
        if last < self.earliest_start {
            return None;
        }
        // A valid route is not longer than the track from the earliest valid
        // start to the end of the span, plus the distance from there to the
        // finish.
        let trace = &free.trace;
        let track = trace.track(self.earliest_start, last) + TRACK_PADDING;
        let from_last = trace.position(last).max_distance(self.goal);
        let bound = track + from_last;
        if limits.iter().all(|&(_, limit)| bound <= limit) {
            return None;
        }
        if span.len == 1 {
            return limits
                .into_iter()
                .any(|(legs, limit)| free.path_length(last, legs) + from_last > limit)
                .then_some(bound);
        }
        let [a, b, c, _] = span.ends();
        let distances = [a, b, c].map(|i| trace.position(i).max_distance(self.goal));
        let can_improve = limits.into_iter().any(|(legs, limit)| {
            let via_last = free.path_length(last, legs) + from_last;
            let via = |(i, distance)| free.path_length(i, legs) + distance;
            let longest = [a, b, c]
                .into_iter()
                .zip(distances)
                .map(via)
                .fold(via_last, f64::max);
            let error = free.summaries[span.middle()].error[legs];
            longest + error + BOUND_PADDING > limit
        });
        can_improve.then_some(bound)
    }

    fn ceiling(&self) -> i32 {
        rules::max_start_altitude(self.altitude)
    }
}

impl Projection {
    /// Prepares the search for a plan.
    ///
    /// Has no effect if the current search is for the same plan and the same
    /// fixes. There must be at least one fix.
    pub fn prepare(&mut self, free: &FreeDistance, glide: FinalGlide) {
        let fixes = free.trace.len();
        let previous = match self.search.take() {
            Some(search) if search.glide == glide && search.fixes == fixes => {
                self.search = Some(search);
                return;
            }
            Some(search) => search.longest,
            None => [None; 2],
        };

        let slope = slope(&free.trace, glide);
        if slope != self.slope {
            self.slope = slope;
            self.tables.clear();
        }

        let start = free.trace.fixes()[fixes - 1];
        let mut search = Search {
            glide,
            path: GlidePath::new(free.trace.ellipsoid(), start, glide),
            fixes,
            task: Task::ImproveStarts,
            last_leg: None,
            last_finish: None,
            longest: [None; 2],
        };
        for turnpoints in selected(free.selected) {
            search.offer(free, turnpoints, Path::at(fixes - 1), None);
            if let Some(path) = previous[turnpoints as usize] {
                search.offer(free, turnpoints, path.turnpoints, None);
            }
        }
        self.search = Some(search);
    }

    /// The distance before the descent on the latest plan.
    pub fn level_distance(&self) -> Option<f64> {
        self.search
            .as_ref()
            .map(|search| search.path.level_distance())
    }

    /// Returns `true` if the search for the latest plan is complete.
    pub fn is_final(&self) -> bool {
        let is_done = |search: &Search| matches!(search.task, Task::Done);
        self.search.as_ref().is_none_or(is_done)
    }

    /// Returns the length in meters, the start and the turnpoints, and the
    /// finish of the longest known projected route.
    ///
    /// Returns `None` if no known route is longer than the real one. If a route
    /// has fewer turnpoints than permitted, some fixes occur more than one time.
    pub fn longest(
        &self,
        free: &FreeDistance,
        turnpoints: Turnpoints,
    ) -> Option<(f64, impl Iterator<Item = usize>, Finish)> {
        let path = self.search.as_ref()?.longest[turnpoints as usize].as_ref()?;
        let is_longer = path.length > free.longest[turnpoints as usize].length;
        let fixes = path.turnpoints.fixes(turnpoints.legs() - 1);
        is_longer.then_some((path.length, fixes, path.finish))
    }

    /// Does one small part of the search for the latest plan.
    ///
    /// The search for the real routes must be final for the same fixes. Only
    /// its distance cache changes. A call in the final state has no effect.
    pub fn step(&mut self, free: &mut FreeDistance) {
        let Some(search) = &mut self.search else {
            return;
        };
        match std::mem::replace(&mut search.task, Task::Done) {
            Task::ImproveStarts => {
                for turnpoints in selected(free.selected) {
                    search.improve_start(free, turnpoints);
                }
                search.task = Task::NextLevel(None);
            }
            Task::NextLevel(previous) => {
                let Some(level) = search.next_level(free, previous) else {
                    return;
                };
                search.task = Task::NextLevel(Some(level.altitude));
                // The interpolation errors of `free` need the same slope limit.
                let has_errors = free.trace.slope() == self.slope;
                let both = RouteSet::FREE_3_TURNPOINTS | RouteSet::FREE_5_TURNPOINTS;
                let mut end = search.fixes;
                if has_errors && free.selected.contains(both) {
                    // Both searches use the same distances to the finish. Skip
                    // the latest spans together while neither route can improve.
                    let limits = [Turnpoints::Three, Turnpoints::Five].map(|turnpoints| {
                        (
                            turnpoints.legs() - 1,
                            search.known_length(free, turnpoints) + SCREEN_TOLERANCE,
                        )
                    });
                    for span in Span::cover(search.fixes) {
                        if level.track_bound(free, span, limits).is_some() {
                            break;
                        }
                        end = span.start;
                    }
                    if end == 0 {
                        return;
                    }
                }
                let turnpoints = selected(free.selected);
                let is_undecided = |&turnpoints: &Turnpoints| {
                    !has_errors
                        || Span::cover(end)
                            .any(|span| search.screen(free, turnpoints, &level, span))
                };
                let undecided: Vec<_> = turnpoints.filter(is_undecided).collect();
                if !undecided.is_empty() {
                    search.task = Task::SearchTable(Level { undecided, ..level });
                }
            }
            Task::SearchTable(mut level) => {
                let table = self.tables.prepare(level.ceiling(), level.earliest_start);
                // Before home, choosing a different prefix can hide a better
                // finish between levels. Keep the complete search there.
                // The row and the glide must also use the same slope limit.
                if level.finish.distance == search.path.length()
                    && free.trace.slope() == self.slope
                    && let Some(sparse) = table.sparse(search.fixes)
                    && search.search_sparse(free, &mut level, sparse).is_ok()
                {
                    search.task = if level.undecided.is_empty() {
                        Task::NextLevel(Some(level.altitude))
                    } else {
                        Task::SearchTable(level)
                    };
                    return;
                }
                if table.fix(table.len()) < search.fixes {
                    table.push(free, self.slope);
                    search.task = Task::SearchTable(level);
                    return;
                }
                for &turnpoints in &level.undecided {
                    for span in Span::cover(table.len()) {
                        search.search_table(free, turnpoints, &level, table, span);
                    }
                }
                search.task = Task::NextLevel(Some(level.altitude));
            }
            Task::Done => {}
        }
    }
}

/// Returns a limit for the slope of the distance bound for all chords between
/// the fixes and the way home.
fn slope(trace: &Trace, glide: FinalGlide) -> f64 {
    let home = Position::from(&glide.home());
    if trace.position(0).chord(home) > NEAR_LIMIT {
        FAR_SLOPE
    } else {
        trace.slope()
    }
}

/// Returns the selected numbers of turnpoints.
fn selected(selected: RouteSet) -> impl Iterator<Item = Turnpoints> {
    let all = [Turnpoints::Three, Turnpoints::Five].into_iter();
    all.filter(move |turnpoints| selected.contains(turnpoints.route()))
}

impl Search {
    /// Returns the highest level below an altitude, without a decision about its
    /// routes.
    ///
    /// Returns `None` if no lower level can give another route.
    fn next_level(&self, free: &FreeDistance, below: Option<i32>) -> Option<Level> {
        let arrival_altitude = self.glide.arrival_altitude();
        let final_altitude = self.path.final_altitude();
        if below.is_some_and(|altitude| altitude <= final_altitude) {
            return None;
        }
        let last = free.trace.altitude(self.fixes - 1);
        let highest = below.map_or(last, |altitude| altitude - 1);
        let multiple = highest.div_euclid(LEVEL_INTERVAL);
        let altitude = multiple.saturating_mul(LEVEL_INTERVAL);
        let altitude = if altitude < final_altitude && final_altitude == arrival_altitude {
            arrival_altitude
        } else {
            altitude
        };

        let ceiling = rules::max_start_altitude(altitude);
        let earliest_start = free.trace.first_valid_start(ceiling);
        if earliest_start == self.fixes {
            return None;
        }
        let finish = self.path.last_point_above(altitude)?;
        Some(Level {
            altitude,
            earliest_start,
            finish,
            goal: Position::from(&finish.fix),
            undecided: Vec::new(),
            spans: Vec::new(),
            remaining: SPANS_PER_LEVEL,
        })
    }

    /// Returns the length in meters that a route must exceed.
    fn known_length(&self, free: &FreeDistance, turnpoints: Turnpoints) -> f64 {
        let real = free.longest[turnpoints as usize].length;
        let projected = self.longest[turnpoints as usize];
        projected.map_or(real, |path| path.length.max(real))
    }

    /// Adds finishes to a path with recorded fixes, and stores the longest route
    /// if it is longer than the known ones.
    ///
    /// The path must have one leg less than the route. The possible finishes are
    /// the last one that the start permits, and `finish`. The caller must check
    /// that the start permits `finish`.
    ///
    /// Returns `true` if a route was stored.
    fn offer(
        &mut self,
        free: &FreeDistance,
        turnpoints: Turnpoints,
        path: Path,
        finish: Option<Finish>,
    ) -> bool {
        let altitude = rules::min_finish_altitude(free.trace.altitude(path.start()));
        let last = match self.last_finish {
            Some(finish) if finish.fix.altitude() == altitude.max(self.path.final_altitude()) => {
                Some(finish)
            }
            _ => self.path.last_point_above(altitude),
        };
        self.last_finish = last;
        let mut is_longer = false;
        for finish in [last, finish].into_iter().flatten() {
            is_longer |= self.improve(free, turnpoints, path, finish);
        }
        is_longer
    }

    /// Stores a route if it is longer than the known ones.
    ///
    /// Returns `true` in this case.
    fn improve(
        &mut self,
        free: &FreeDistance,
        turnpoints: Turnpoints,
        path: Path,
        finish: Finish,
    ) -> bool {
        let legs = turnpoints.legs();
        let last = path.last_turnpoint(legs);
        let distance = match self.last_leg {
            Some((index, along, distance)) if index == last && along == finish.distance => distance,
            _ => {
                let bound = free
                    .trace
                    .position(last)
                    .max_distance(Position::from(&finish.fix));
                if path.length + bound <= self.known_length(free, turnpoints) {
                    return false;
                }
                let distance = free
                    .trace
                    .ellipsoid()
                    .distance(&free.trace.fixes()[last], &finish.fix);
                self.last_leg = Some((last, finish.distance, distance));
                distance
            }
        };
        let length = path.length + distance;
        if length <= self.known_length(free, turnpoints) {
            return false;
        }
        let route = ProjectedPath {
            length,
            last_leg: distance,
            turnpoints: path,
            finish,
        };
        self.longest[turnpoints as usize] = Some(route);
        if turnpoints == Turnpoints::Three && length > self.known_length(free, Turnpoints::Five) {
            // The finish has no index, but `Path::pad()` needs all legs.
            let turnpoints = path.extend(legs - 1, self.fixes, 0.).pad(legs);
            self.longest[Turnpoints::Five as usize] = Some(ProjectedPath {
                turnpoints,
                ..route
            });
        }
        true
    }

    /// Offers a path, and looks for a better start if the route is longer than
    /// the known ones.
    fn offer_with_best_start(
        &mut self,
        free: &mut FreeDistance,
        turnpoints: Turnpoints,
        path: Path,
        finish: Finish,
    ) {
        if self.offer(free, turnpoints, path, Some(finish)) {
            self.improve_start(free, turnpoints);
        }
    }

    /// Adds one sample or checks at most one candidate for the last turnpoint.
    ///
    /// # Errors
    ///
    /// Returns [`FullTable`] when the sparse search reaches a limit. The
    /// complete table then searches all remaining routes from the beginning.
    fn search_sparse(
        &mut self,
        free: &mut FreeDistance,
        level: &mut Level,
        table: &mut Sparse,
    ) -> Result<(), FullTable> {
        if !table.row.prepare(&free.trace, self.fixes - 1) {
            return Ok(());
        }
        let turnpoints = level.undecided[0];
        let legs = turnpoints.legs() - 1;
        if level.spans.is_empty() {
            // Visit the latest fixes first, as in the complete table.
            level.spans.extend(Span::cover(self.fixes));
            level.spans.reverse();
        }
        let limit = self.known_length(free, turnpoints) + SEARCH_TOLERANCE;
        let budget = level.remaining.min(SPANS_PER_STEP);
        let mut remaining = budget;
        while let Some(span) = level.spans.pop() {
            remaining = remaining.checked_sub(1).ok_or(FullTable)?;
            let bound = table.row.upper_bound(&free.trace, span, legs, level.goal);
            if bound <= limit {
                continue;
            }
            if span.len > 1 {
                level.spans.extend(span.halves());
                continue;
            }
            let end = span.start;
            let last = free.trace.position(end).max_distance(level.goal);
            if free.path_length(end, legs) + last <= limit {
                continue;
            }
            let path = table.path(free, end, legs, limit - last, &mut remaining)?;
            if path.length + last > limit {
                self.offer_with_best_start(free, turnpoints, path, level.finish);
            }
            break;
        }
        level.remaining -= budget - remaining;
        if level.spans.is_empty() {
            level.undecided.remove(0);
        }
        Ok(())
    }

    /// Looks for a longer route in a span of last turnpoints, with the prefixes
    /// without a ceiling.
    ///
    /// Returns `true` if there can be a longer route to the finish of the level
    /// that these prefixes cannot give.
    fn screen(
        &mut self,
        free: &mut FreeDistance,
        turnpoints: Turnpoints,
        level: &Level,
        span: Span,
    ) -> bool {
        let legs = turnpoints.legs() - 1;
        let limit = self.known_length(free, turnpoints) + SCREEN_TOLERANCE;
        let Some(track_bound) = level.track_bound(free, span, [(legs, limit)]) else {
            return false;
        };
        if span.len > 1 {
            let [left, right] = span.halves();
            return self.screen(free, turnpoints, level, right)
                || self.screen(free, turnpoints, level, left);
        }

        let first = level.earliest_start;
        let path = free.path(span.start, legs);
        if free.is_valid(&path, level.ceiling()) {
            self.offer_with_best_start(free, turnpoints, path, level.finish);
            return false;
        }
        // The route with the earliest valid start can be sufficient to exclude
        // all others.
        if first <= path.second() {
            let change = free.trace.cached_distance(first, path.second())
                - free.trace.cached_distance(path.start(), path.second());
            let path = path.with_start(first, change);
            self.offer_with_best_start(free, turnpoints, path, level.finish);
        }
        track_bound > self.known_length(free, turnpoints) + SCREEN_TOLERANCE
    }

    /// Looks for a longer route in a span of last turnpoints, with the prefixes
    /// of the table for the level.
    fn search_table(
        &mut self,
        free: &mut FreeDistance,
        turnpoints: Turnpoints,
        level: &Level,
        table: &Table,
        span: Span,
    ) {
        let legs = turnpoints.legs() - 1;
        let via = |free: &FreeDistance, entry| {
            let position = free.trace.position(table.fix(entry));
            table.length(entry, legs) + position.max_distance(level.goal)
        };
        if span.len > 4 {
            let longest = span
                .ends()
                .into_iter()
                .map(|i| via(free, i))
                .fold(0., f64::max);
            let bound = longest + table.interpolation_error(span, legs) + BOUND_PADDING;
            if bound > self.known_length(free, turnpoints) + SEARCH_TOLERANCE {
                let [left, right] = span.halves();
                self.search_table(free, turnpoints, level, table, right);
                self.search_table(free, turnpoints, level, table, left);
            }
            return;
        }
        for entry in (span.start..=span.last()).rev() {
            if via(free, entry) > self.known_length(free, turnpoints) + SEARCH_TOLERANCE {
                let path = table.path(free, entry, legs);
                self.offer_with_best_start(free, turnpoints, path, level.finish);
            }
        }
    }

    /// Looks for a better start and the finish that it permits, with the
    /// turnpoints of the longest projected route.
    ///
    /// A better start can be lower and closer to the first turnpoint, because
    /// the finish can then be closer to home.
    ///
    /// The bounds use the convex distance to the way home, see [`GlidePath`]. At
    /// greater distances, this function can miss a better start.
    fn improve_start(&mut self, free: &mut FreeDistance, turnpoints: Turnpoints) {
        let Some(route) = self.longest[turnpoints as usize] else {
            return;
        };
        let path = route.turnpoints;
        let next = path.second();
        let first_leg = free.trace.cached_distance(path.start(), next);
        let trace = &free.trace;
        let last = trace.fixes()[path.last_turnpoint(turnpoints.legs())];
        // The legs between the first and the last turnpoint do not change.
        let rest = path.length - first_leg;

        let way = self.path;
        let bend = route.finish.distance;
        let distance = |fix| trace.ellipsoid().distance(&last, fix);
        let to_current = distance(&trace.fixes()[self.fixes - 1]);
        let to_finish = route.last_leg;
        let to_home = if bend == way.length() {
            to_finish
        } else {
            distance(&self.glide.home())
        };
        // Returns an upper bound for the last leg to all finishes that the
        // altitude of a start permits, or `None` if it permits none. A convex
        // function is not above the line between two of its points.
        let max_last_leg = |start_altitude| {
            let finish_altitude = rules::min_finish_altitude(start_altitude);
            let distance = way.distance_above(finish_altitude)?;
            let bound = if distance > bend {
                let t = (distance - bend) / (way.length() - bend);
                to_finish + (to_home - to_finish) * t
            } else if distance > 0. {
                to_current + (to_finish - to_current) * distance / bend
            } else {
                to_current
            };
            Some(bound.max(to_current))
        };

        let mut spans: Vec<_> = Span::cover(next + 1).collect();
        while let Some(span) = spans.pop() {
            let Some(last_leg) = max_last_leg(free.lowest_altitude(span)) else {
                continue;
            };
            let longest = if span.len == 1 {
                free.trace.max_distance(span.start, next)
            } else {
                let distances = span
                    .ends()
                    .map(|start| free.trace.max_distance(start, next));
                let error = free.summaries[span.middle()].error[0] + BOUND_PADDING;
                distances.into_iter().fold(0., f64::max) + error
            };
            let known = self.known_length(free, turnpoints);
            if longest + rest + last_leg <= known + START_TOLERANCE {
                continue;
            }
            if span.len > 1 {
                spans.extend(span.halves());
                continue;
            }
            let change = free.trace.cached_distance(span.start, next) - first_leg;
            self.offer(free, turnpoints, path.with_start(span.start, change), None);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geodesic::NEAR_SLOPE;
    use crate::testing::fix;

    #[test]
    fn complete_table_before_home_or_after_exhausting_the_budget() {
        let mut free = FreeDistance::new(RouteSet::FREE_3_TURNPOINTS);
        for _ in 0..16_384 {
            free.push(fix(0., 0., 300));
        }
        while !free.is_final() {
            free.step();
        }
        for arrival in [200, 300] {
            let mut projection = Projection::default();
            let glide = FinalGlide::new(0., 1., arrival, 40.).unwrap();
            projection.prepare(&free, glide);
            let search = projection.search.as_mut().unwrap();
            let mut level = search.next_level(&free, None).unwrap();
            let ceiling = level.ceiling();
            level.undecided.push(Turnpoints::Three);
            if arrival == 300 {
                level.remaining = 0;
            }
            search.task = Task::SearchTable(level);

            // Before home the first step adds an entry. At home the search
            // prepares the row before it runs out of spans.
            projection.step(&mut free);
            let entries = projection.tables.prepare(ceiling, 0).len();
            assert_eq!(entries, usize::from(arrival == 200));
            while !projection.is_final() {
                projection.step(&mut free);
            }
            let table = projection.tables.prepare(ceiling, 0);
            assert_eq!(table.len(), free.trace.len());
            assert!(table.sparse(free.trace.len()).is_none());
        }
    }

    #[test]
    fn shared_bound_keeps_spans_that_can_improve_only_one_route() {
        let mut free = FreeDistance::new(RouteSet::FREE_3_TURNPOINTS | RouteSet::FREE_5_TURNPOINTS);
        for i in 0..6 {
            free.push(fix(0., f64::from(i % 2), 500));
        }
        while !free.is_final() {
            free.step();
        }
        let home = fix(0., 1., 500);
        let level = Level {
            altitude: 500,
            earliest_start: 0,
            finish: Finish {
                fix: home,
                distance: 0.,
            },
            goal: Position::from(&home),
            undecided: Vec::new(),
            spans: Vec::new(),
            remaining: SPANS_PER_LEVEL,
        };
        for span in [Span { start: 5, len: 1 }, Span { start: 4, len: 2 }] {
            let possible = |three, five| {
                level
                    .track_bound(&free, span, [(3, three), (5, five)])
                    .is_some()
            };
            assert!(possible(500_000., 500_000.));
            assert!(possible(300_000., 600_000.));
            assert!(!possible(500_000., 600_000.));
        }
    }

    #[test]
    fn slope_limit_for_a_distant_home() {
        let mut trace = Trace::new();
        trace.push(fix(0., 0., 500));
        let slope_to = |longitude| slope(&trace, FinalGlide::new(0., longitude, 0, 40.).unwrap());
        assert_eq!(slope_to(17.), NEAR_SLOPE);
        assert_eq!(slope_to(19.), FAR_SLOPE);
    }
}
