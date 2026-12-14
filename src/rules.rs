//! Contest rules that a route must obey.

/// The longest permitted distance in meters between the start and the finish of
/// a [closed route](crate::closed).
pub const MAX_CLOSING_DISTANCE: f64 = 1000.;

/// The longest permitted time in seconds between the start and the finish of a
/// [speed route](crate::speed).
pub const MAX_SPEED_DURATION: i32 = 7200;

/// Returns the highest start altitude in meters that the 1000 m rule permits
/// for a finish altitude in meters.
///
/// The [`free`](crate::free) module calls the result the *ceiling*. The start
/// altitude must be lower than the finish altitude plus 1000 m. Altitudes are
/// whole meters, so the largest permitted altitude loss is 999 m. All start
/// altitudes are valid if the result is `i32::MAX`.
pub fn max_start_altitude(finish: i32) -> i32 {
    finish.saturating_add(999)
}

/// Returns the lowest finish altitude in meters that the 1000 m rule permits
/// for a start altitude in meters.
pub fn min_finish_altitude(start: i32) -> i32 {
    start.saturating_sub(999)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn altitude_loss_of_1000_meters_is_invalid() {
        assert_eq!(max_start_altitude(500), 1499);
        assert_eq!(max_start_altitude(-100), 899);
        assert_eq!(max_start_altitude(i32::MAX - 5), i32::MAX);

        assert_eq!(min_finish_altitude(1499), 500);
        assert_eq!(min_finish_altitude(i32::MIN + 5), i32::MIN);
    }
}
