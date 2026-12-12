//! Contest rules that a route must obey.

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn altitude_loss_of_1000_meters_is_invalid() {
        assert_eq!(max_start_altitude(500), 1499);
        assert_eq!(max_start_altitude(-100), 899);
        assert_eq!(max_start_altitude(i32::MAX - 5), i32::MAX);
    }
}
