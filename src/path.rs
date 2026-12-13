/// The number of legs of a path with five turnpoints.
pub const MAX_LEGS: usize = 6;

/// A start, turnpoints, and an end in time order.
///
/// A path does not always obey the [rules](crate::rules). A leg can start and
/// end at the same fix. Such a leg has no length, so a path with few turnpoints
/// is also a path with more legs.
#[derive(Clone, Copy, Debug)]
pub struct Path {
    /// The sum of the distances of all legs in meters.
    pub length: f64,
    /// The indices of the fixes.
    ///
    /// A path with k legs uses the first k + 1 entries. The other entries have
    /// no meaning.
    fixes: [u32; MAX_LEGS + 1],
}

impl Path {
    /// Returns a path that stays at one fix.
    ///
    /// It can have any number of legs.
    pub const fn at(fix: usize) -> Self {
        Self {
            length: 0.,
            fixes: [fix as u32; MAX_LEGS + 1],
        }
    }

    /// Adds a leg to a path with `legs` legs.
    ///
    /// The new leg ends at `end` and has a length of `distance` meters.
    pub fn extend(mut self, legs: usize, end: usize, distance: f64) -> Self {
        self.length += distance;
        self.fixes[legs + 1] = end as u32;
        self
    }

    pub fn start(&self) -> usize {
        self.fixes[0] as usize
    }

    /// Returns the fix after the start.
    pub fn second(&self) -> usize {
        self.fixes[1] as usize
    }

    /// Returns the fix before the end of a path with `legs` legs.
    pub fn last_turnpoint(&self, legs: usize) -> usize {
        self.fixes[legs - 1] as usize
    }

    /// Replaces the start.
    ///
    /// `change` is the change of the length in meters.
    pub fn with_start(mut self, start: usize, change: f64) -> Self {
        self.length += change;
        self.fixes[0] = start as u32;
        self
    }

    /// Adds legs without a length at the start of a path with `legs` legs, so
    /// that it has [`MAX_LEGS`] legs.
    pub fn pad(mut self, legs: usize) -> Self {
        let padding = MAX_LEGS - legs;
        self.fixes.copy_within(..=legs, padding);
        let start = self.fixes[0];
        self.fixes[..padding].fill(start);
        self
    }

    /// Returns the indices of all fixes of a path with `legs` legs.
    pub fn fixes(&self, legs: usize) -> impl Iterator<Item = usize> {
        self.fixes[..=legs].iter().map(|&fix| fix as usize)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pad_repeats_the_start() {
        let path = Path::at(3).extend(0, 5, 10.).extend(1, 8, 20.);
        assert_eq!(path.fixes(2).collect::<Vec<_>>(), [3, 5, 8]);

        let padded = path.pad(2);
        assert_eq!(padded.length, 30.);
        let fixes: Vec<_> = padded.fixes(MAX_LEGS).collect();
        assert_eq!(fixes, [3, 3, 3, 3, 3, 5, 8]);
    }
}
