use std::fmt;
use std::ops::{BitOr, BitOrAssign};

/// The routes that a [`ContestOptimizer`](crate::ContestOptimizer) looks for.
///
/// There is a constant for each route in [`Routes`](crate::Routes), and one for
/// the routes of each [score](crate::Routes#scores). Combine them with `|`.
///
/// # Examples
///
/// ```
/// use aeroscore::RouteSet;
///
/// let mut routes = RouteSet::WEGLIDE | RouteSet::STRAIGHT_LINE;
/// assert!(routes.contains(RouteSet::TRIANGLE));
/// assert!(!routes.contains(RouteSet::DMST_FREE));
///
/// routes |= RouteSet::FREE_3_TURNPOINTS;
/// assert!(routes.contains(RouteSet::DMST_FREE));
/// ```
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct RouteSet(u8);

impl RouteSet {
    /// No routes.
    pub const EMPTY: Self = Self(0);

    /// [`Routes::free_5_turnpoints`](crate::Routes::free_5_turnpoints)
    pub const FREE_5_TURNPOINTS: Self = Self(1 << 0);
    /// [`Routes::free_3_turnpoints`](crate::Routes::free_3_turnpoints)
    pub const FREE_3_TURNPOINTS: Self = Self(1 << 1);
    /// [`Routes::triangle`](crate::Routes::triangle)
    pub const TRIANGLE: Self = Self(1 << 2);
    /// [`Routes::out_and_return`](crate::Routes::out_and_return)
    pub const OUT_AND_RETURN: Self = Self(1 << 3);
    /// [`Routes::straight_line`](crate::Routes::straight_line)
    pub const STRAIGHT_LINE: Self = Self(1 << 4);
    /// [`Routes::olc_distance`](crate::Routes::olc_distance)
    pub const OLC_DISTANCE: Self = Self(1 << 5);
    /// [`Routes::speed_2_turnpoints`](crate::Routes::speed_2_turnpoints)
    pub const SPEED_2_TURNPOINTS: Self = Self(1 << 6);
    /// [`Routes::speed_3_turnpoints`](crate::Routes::speed_3_turnpoints)
    pub const SPEED_3_TURNPOINTS: Self = Self(1 << 7);

    /// The routes of [`Routes::weglide()`](crate::Routes::weglide).
    pub const WEGLIDE: Self = Self::FREE_5_TURNPOINTS
        .union(Self::TRIANGLE)
        .union(Self::OUT_AND_RETURN);
    /// The routes of [`Routes::dmst_free()`](crate::Routes::dmst_free).
    pub const DMST_FREE: Self = Self::FREE_3_TURNPOINTS
        .union(Self::TRIANGLE)
        .union(Self::OUT_AND_RETURN)
        .union(Self::STRAIGHT_LINE);
    /// The routes of [`Routes::olc_plus()`](crate::Routes::olc_plus).
    pub const OLC_PLUS: Self = Self::FREE_5_TURNPOINTS
        .union(Self::TRIANGLE)
        .union(Self::OLC_DISTANCE);
    /// The route of [`Routes::weglide_speed()`](crate::Routes::weglide_speed).
    pub const WEGLIDE_SPEED: Self = Self::SPEED_2_TURNPOINTS;
    /// The route of [`Routes::dmst_speed()`](crate::Routes::dmst_speed).
    pub const DMST_SPEED: Self = Self::SPEED_2_TURNPOINTS;
    /// The route of [`Routes::speed_olc()`](crate::Routes::speed_olc).
    pub const SPEED_OLC: Self = Self::SPEED_3_TURNPOINTS;

    /// All routes.
    pub const ALL: Self = Self::WEGLIDE
        .union(Self::DMST_FREE)
        .union(Self::OLC_PLUS)
        .union(Self::WEGLIDE_SPEED)
        .union(Self::SPEED_OLC);

    /// Each single route with its name.
    pub(crate) const NAMES: [(Self, &str); 8] = [
        (Self::FREE_5_TURNPOINTS, "FREE_5_TURNPOINTS"),
        (Self::FREE_3_TURNPOINTS, "FREE_3_TURNPOINTS"),
        (Self::TRIANGLE, "TRIANGLE"),
        (Self::OUT_AND_RETURN, "OUT_AND_RETURN"),
        (Self::STRAIGHT_LINE, "STRAIGHT_LINE"),
        (Self::OLC_DISTANCE, "OLC_DISTANCE"),
        (Self::SPEED_2_TURNPOINTS, "SPEED_2_TURNPOINTS"),
        (Self::SPEED_3_TURNPOINTS, "SPEED_3_TURNPOINTS"),
    ];

    /// Returns `true` if this set has all routes of the other one.
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// Returns `true` if the two sets have at least one common route.
    pub(crate) const fn intersects(self, other: Self) -> bool {
        self.0 & other.0 != 0
    }

    const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

impl BitOr for RouteSet {
    type Output = Self;

    fn bitor(self, other: Self) -> Self {
        self.union(other)
    }
}

impl BitOrAssign for RouteSet {
    fn bitor_assign(&mut self, other: Self) {
        *self = *self | other;
    }
}

/// Lists the names of the routes.
impl fmt::Debug for RouteSet {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let selected = Self::NAMES.iter().filter(|route| self.contains(route.0));
        let names: Vec<_> = selected.map(|route| route.1).collect();
        write!(f, "RouteSet({})", names.join(" | "))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn debug() {
        let routes = RouteSet::SPEED_OLC | RouteSet::TRIANGLE;
        assert_eq!(
            format!("{routes:?}"),
            "RouteSet(TRIANGLE | SPEED_3_TURNPOINTS)"
        );
        assert_eq!(format!("{:?}", RouteSet::EMPTY), "RouteSet()");
    }
}
