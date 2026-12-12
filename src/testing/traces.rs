//! Generated flights.

use super::{Rng, fix};
use crate::Fix;
use std::f64::consts::TAU;

const METERS_PER_DEGREE: f64 = 111_320.;

/// Offsets from a place to the east and to the north, and an altitude.
///
/// All values are in meters.
type Offset = (f64, f64, f64);

/// Converts the offsets from a place to fixes.
///
/// The offsets must not go beyond a pole, because the latitude would then be
/// invalid.
fn place((latitude, longitude): (f64, f64), offsets: &[Offset]) -> Vec<Fix> {
    let scale = METERS_PER_DEGREE * latitude.to_radians().cos();
    offsets
        .iter()
        .map(|&(east, north, altitude)| {
            let longitude = longitude + east / scale;
            fix(
                latitude + north / METERS_PER_DEGREE,
                (longitude + 180.).rem_euclid(360.) - 180.,
                altitude.round() as i32,
            )
        })
        .collect()
}

/// Wanders with steps of 0.2 to 2 km and turns by at most 0.8 radians at each
/// fix.
fn wander(rng: &mut Rng, n: usize) -> Vec<Offset> {
    let (mut east, mut north) = (0., 0.);
    let mut altitude = rng.range(800., 2500.);
    let mut heading = rng.range(0., TAU);
    (0..n)
        .map(|_| {
            let offset = (east, north, altitude);
            heading += rng.range(-0.8, 0.8);
            let step = rng.range(200., 2000.);
            east += step * heading.sin();
            north += step * heading.cos();
            altitude = (altitude + rng.range(-150., 150.)).clamp(300., 3000.);
            offset
        })
        .collect()
}

/// Wanders from approximately 4,000 m down to 300 m, so most starts are too
/// high for the last finishes.
fn descend(rng: &mut Rng, n: usize) -> Vec<Offset> {
    let mut offsets = wander(rng, n);
    for (i, (_, _, altitude)) in offsets.iter_mut().enumerate() {
        *altitude = 4000. - 3700. * i as f64 / n as f64 + rng.range(-100., 100.);
    }
    offsets
}

/// Climbs in circles with a radius of approximately 150 m, so many routes have
/// almost the same length.
fn circle(rng: &mut Rng, n: usize) -> Vec<Offset> {
    let fixes_per_turn = rng.range(5., 9.);
    let (drift_east, drift_north) = (rng.range(-20., 20.), rng.range(-20., 20.));
    (0..n)
        .map(|i| {
            let angle = i as f64 / fixes_per_turn * TAU;
            let radius = rng.range(130., 170.);
            (
                radius * angle.sin() + drift_east * i as f64,
                radius * angle.cos() + drift_north * i as f64,
                600. + 60. * i as f64,
            )
        })
        .collect()
}

/// Glides along a line with steps of approximately 3 km.
fn glide(rng: &mut Rng, n: usize) -> Vec<Offset> {
    let (sin, cos) = rng.range(0., TAU).sin_cos();
    (0..n)
        .map(|i| {
            let along = 3000. * i as f64 + rng.range(-100., 100.);
            let across = rng.range(-200., 200.);
            (
                along * sin + across * cos,
                along * cos - across * sin,
                2500. - 60. * i as f64 + rng.range(-30., 30.),
            )
        })
        .collect()
}

/// Flies along a ridge and back.
fn out_and_return(rng: &mut Rng, n: usize) -> Vec<Offset> {
    let (sin, cos) = rng.range(0., TAU).sin_cos();
    let length = rng.range(20_000., 200_000.);
    (0..n)
        .map(|i| {
            let along = length * (1. - (2. * i as f64 / n as f64 - 1.).abs());
            let across = rng.range(-500., 500.);
            (
                along * sin + across * cos,
                along * cos - across * sin,
                1500. + rng.range(-700., 700.),
            )
        })
        .collect()
}

/// Wanders and repeats some fixes.
fn wander_with_stops(rng: &mut Rng, n: usize) -> Vec<Offset> {
    let mut offsets = wander(rng, n);
    for i in 1..n {
        if rng.unit() < 0.4 {
            offsets[i] = offsets[i - 1];
        }
    }
    offsets
}

/// Wanders and changes between altitudes at the limit of the 1000 m rule.
fn wander_at_limits(rng: &mut Rng, n: usize) -> Vec<Offset> {
    const ALTITUDES: [f64; 7] = [2000., 1999., 2001., 1000., 999., 1001., 0.];
    let mut offsets = wander(rng, n);
    for (_, _, altitude) in &mut offsets {
        *altitude = ALTITUDES[rng.index(ALTITUDES.len())];
    }
    offsets
}

/// Returns one flight of `n` fixes for each flight style.
///
/// Some flights are at the equator, near a pole, or cross the antimeridian.
pub fn scenarios(seed: u64, n: usize) -> Vec<(String, Vec<Fix>)> {
    type Style = fn(&mut Rng, usize) -> Vec<Offset>;
    const STYLES: [(&str, Style); 7] = [
        ("wander", wander),
        ("descend", descend),
        ("circle", circle),
        ("glide", glide),
        ("out and return", out_and_return),
        ("wander with stops", wander_with_stops),
        ("wander at limits", wander_at_limits),
    ];
    const STARTS: [(f64, f64); 5] = [
        (50., 8.),
        (0., 30.),
        (-42., 179.99),
        (0.1, -179.99),
        (84., 179.9),
    ];

    STYLES
        .iter()
        .enumerate()
        .map(|(i, (name, style))| {
            let start = STARTS[(seed as usize + i) % STARTS.len()];
            let offsets = style(&mut Rng::new(seed), n);
            let name = format!("{name} from {start:?} with seed {seed}");
            (name, place(start, &offsets))
        })
        .collect()
}

/// Moves approximately one of `interval` fixes to a random place on the globe.
pub fn with_jumps(rng: &mut Rng, fixes: &[Fix], interval: usize) -> Vec<Fix> {
    fixes
        .iter()
        .map(|original| match rng.index(interval) {
            0 => {
                let position = rng.fix();
                fix(
                    position.latitude(),
                    position.longitude(),
                    original.altitude(),
                )
            }
            _ => *original,
        })
        .collect()
}

/// Glides 6 degrees to the east and loses approximately `descent` meters.
///
/// Up to three fixes are at random places on the globe.
///
/// The flight has only approximately 250 places, and its altitudes are
/// multiples of 20 m. This limits the time that the brute-force solver needs.
pub fn long_descent_with_jumps(seed: u64, n: usize, descent: usize) -> Vec<Fix> {
    const PLACES: usize = 250;
    const JUMPS: usize = 3;
    let mut rng = Rng::new(seed);
    let places: Vec<_> = (0..PLACES)
        .map(|i| (rng.range(46.95, 47.05), 8. + 6. * i as f64 / PLACES as f64))
        .collect();
    let mut fixes: Vec<_> = (0..n)
        .map(|i| {
            let place = (i * PLACES / n + rng.index(9)).clamp(4, PLACES + 3) - 4;
            let altitude = 5000 - descent * i / n + 60 * rng.index(3);
            let (latitude, longitude) = places[place];
            fix(latitude, longitude, altitude as i32 / 20 * 20)
        })
        .collect();
    for _ in 0..JUMPS {
        let original = &mut fixes[rng.index(n)];
        let position = rng.fix();
        *original = fix(
            position.latitude(),
            position.longitude(),
            original.altitude(),
        );
    }
    fixes
}

pub fn wait(n: usize) -> Vec<Fix> {
    vec![fix(50., 8., 500); n]
}

/// Glides along the equator.
pub fn straight_glide(n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| fix(0., 0.000_32 * i as f64, 5000 - (i / 10) as i32))
        .collect()
}

/// Glides with a wave in the track and in the altitude.
///
/// Many routes have almost the same length.
pub fn wave(n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let x = i as f64;
            let altitude = 3800. - x / 3. + 800. * (x / 233.).cos();
            let latitude = 47. + 0.004 * (x / 201.).sin();
            fix(latitude, 8. + 0.000_4 * x, altitude as i32)
        })
        .collect()
}

/// Glides and changes between two sides of a straight line with each fix.
pub fn zigzag(n: usize) -> Vec<Fix> {
    (0..n)
        .map(|i| {
            let latitude = 48. + 0.000_1 * (i % 2) as f64;
            fix(latitude, 8. + 0.000_4 * i as f64, 2700 - (i / 4) as i32)
        })
        .collect()
}
