use super::*;
use claims::{assert_err, assert_matches, assert_ok};

#[test]
fn valid_final_glide() {
    let glide = assert_ok!(FinalGlide::new(50.8, -6.2, -40, 38.5));
    assert_eq!(glide.latitude(), 50.8);
    assert_eq!(glide.longitude(), -6.2);
    assert_eq!(glide.arrival_altitude(), -40);
    assert_eq!(glide.glide_ratio(), 38.5);
}

#[test]
fn invalid_final_glide() {
    for glide_ratio in [0., -40., f64::INFINITY, f64::NAN] {
        let error = assert_err!(FinalGlide::new(50., 6., 200, glide_ratio));
        assert_matches!(error, InvalidFinalGlide::GlideRatio(_));
    }
    let error = assert_err!(FinalGlide::new(50., 6., 200, -0.5));
    assert_eq!(error.to_string(), "invalid glide ratio: -0.5");

    let error = assert_err!(FinalGlide::new(91., 6., 200, 40.));
    let message = "invalid coordinates: latitude 91, longitude 6";
    assert_eq!(error.to_string(), message);
}
