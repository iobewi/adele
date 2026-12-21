//! ATT-04 independent geometric and norm oracles (host-only f64).
use attitude_estimator::{
    AccelCalibration, AccelReference, AccelReferenceError, AccelerationAid, AccelerationHint,
    AccelerationSource, BodySample, Calibration, Corrected, InertialSample, Measurement, Mounting,
    PitchError, SampleTime, SignedAxis, SpecificForce,
};

const TIME: SampleTime = SampleTime::from_us(2404);
const Q30: f64 = (1_u64 << 30) as f64;

fn sample(force: [i32; 3]) -> InertialSample {
    InertialSample {
        sample_time: TIME,
        specific_force: Measurement::Available(SpecificForce::from_ug(force).unwrap()),
        angular_velocity: Measurement::Missing,
        acceleration_aid: AccelerationAid::Absent,
    }
}

fn reference(force: [i32; 3]) -> Result<AccelReference, AccelReferenceError> {
    let body = Calibration::IDENTITY.correct_and_mount(&sample(force), Mounting::IDENTITY);
    AccelReference::from_sample(&body)
}

fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn check_geometry(force: [i32; 3]) {
    let r = reference(force).unwrap();
    let raw = force.map(f64::from);
    let len = norm(raw);
    let true_up = raw.map(|v| v / len);
    let q = r.up().q30().map(|v| f64::from(v) / Q30);
    let norm_error_lsb = (norm(q) - 1.0).abs() * Q30;
    assert!(
        norm_error_lsb <= 8.0,
        "{force:?}: norm error {norm_error_lsb}"
    );
    let direction_error = norm(cross(true_up, q)).atan2(dot(true_up, q)).to_degrees();
    assert!(direction_error <= 0.002, "{force:?}: {direction_error} deg");
    assert_eq!(r.norm_ug(), len.floor() as u32);
    assert_eq!(r.sample_time(), TIME);
    assert_eq!(r.up().upright_hemisphere(), force[2] > 0);
    let transverse = raw[1].hypot(raw[2]);
    let pitch = (-raw[0]).atan2(transverse).to_degrees();
    if transverse / len < 5_f64.to_radians().sin() {
        assert_eq!(r.pitch_mdeg(), Err(PitchError::NearSingularity));
    } else {
        let estimate_mdeg = r.pitch_mdeg().unwrap();
        let error = (f64::from(estimate_mdeg) - pitch * 1_000.0).abs();
        assert!(error <= 2.0, "{force:?}: {error} mdeg");
    }
}

#[test]
fn dense_pitch_roll_grid_matches_independent_reference() {
    // Includes inverted, lateral and pure pitch directions. The oracle operates
    // on quantized inputs, separating sensor quantization from estimator error.
    for pitch in (-90..=90).step_by(2) {
        for roll in (-180..=180).step_by(5) {
            let p = f64::from(pitch).to_radians();
            let r = f64::from(roll).to_radians();
            let truth = [-p.sin(), r.sin() * p.cos(), r.cos() * p.cos()];
            check_geometry(truth.map(|v| (v * 1_000_000.0).round() as i32));
        }
    }
}

#[test]
fn geometry_extremes_axes_and_octants() {
    for x in [-16_000_000, -250_000, 0, 250_000, 16_000_000] {
        for y in [-16_000_000, -250_000, 0, 250_000, 16_000_000] {
            for z in [-16_000_000, -250_000, 0, 250_000, 16_000_000] {
                if [x, y, z] != [0; 3] {
                    check_geometry([x, y, z]);
                }
            }
        }
    }
    let up = reference([0, 0, 1_000_000]).unwrap();
    let down = reference([0, 0, -1_000_000]).unwrap();
    assert_eq!(up.pitch_mdeg(), Ok(0));
    assert_eq!(down.pitch_mdeg(), Ok(0));
    assert!(up.up().upright_hemisphere());
    assert!(!down.up().upright_hemisphere());
    assert_eq!(up.up().q30(), [0, 0, 1 << 30]);
    assert_eq!(down.up().q30(), [0, 0, -(1 << 30)]);
    assert_eq!(
        reference([-1_000_000, 0, 0]).unwrap().pitch_mdeg(),
        Err(PitchError::NearSingularity)
    );
    assert_eq!(
        reference([1_000_000, 0, 0]).unwrap().pitch_mdeg(),
        Err(PitchError::NearSingularity)
    );
}

#[test]
fn sign_zero_and_singularity_threshold() {
    assert_eq!(
        reference([-500_000, 0, 500_000]).unwrap().pitch_mdeg(),
        Ok(45_000)
    );
    assert_eq!(
        reference([500_000, 0, 500_000]).unwrap().pitch_mdeg(),
        Ok(-45_000)
    );
    for p_mdeg in [-85_010, -84_990, -1, 0, 1, 84_990, 85_010] {
        let p = (f64::from(p_mdeg) / 1_000.0).to_radians();
        let force = [
            (-p.sin() * 1_000_000.0).round() as i32,
            0,
            (p.cos() * 1_000_000.0).round() as i32,
        ];
        check_geometry(force);
        let got = reference(force).unwrap().pitch_mdeg();
        if p_mdeg.abs() > 85_000 {
            assert_eq!(got, Err(PitchError::NearSingularity));
        } else {
            assert!((got.unwrap() - p_mdeg).abs() <= 2);
        }
    }
}

#[test]
fn norm_score_boundaries_and_monotonicity() {
    for n in [
        250_000, 849_999, 850_000, 850_001, 900_000, 949_999, 950_000, 950_001, 1_000_000,
        1_049_999, 1_050_000, 1_050_001, 1_100_000, 1_149_999, 1_150_000, 1_150_001, 16_000_000,
    ] {
        let r = reference([0, 0, n]).unwrap();
        let deviation = (f64::from(n) - 1_000_000.0).abs();
        let expected = ((150_000.0 - deviation) / 100_000.0).clamp(0.0, 1.0);
        assert_eq!(r.norm_score_q16(), (expected * 65_536.0).round() as u32);
    }
    for error in (0..=200_000).step_by(251) {
        let positive = reference([0, 0, 1_000_000 + error])
            .unwrap()
            .norm_score_q16();
        let negative = reference([0, 0, 1_000_000 - error])
            .unwrap()
            .norm_score_q16();
        assert_eq!(positive, negative);
        let next = reference([0, 0, 1_000_001 + error])
            .unwrap()
            .norm_score_q16();
        assert!(next <= positive);
    }
    assert_eq!(
        reference([0, 0, 1_100_000]).unwrap().norm_score_q16(),
        32_768
    );
}

#[test]
fn explicitly_unavailable_or_low_norm_measurements_are_rejected() {
    for force in [[0; 3], [0, 0, 249_999], [144_000; 3]] {
        assert_eq!(reference(force), Err(AccelReferenceError::NormTooSmall));
    }
    assert!(reference([0, 0, 250_000]).is_ok());
    let mut body =
        Calibration::IDENTITY.correct_and_mount(&sample([0, 0, 1_000_000]), Mounting::IDENTITY);
    for (status, error) in [
        (Corrected::Missing, AccelReferenceError::Missing),
        (Corrected::Saturated, AccelReferenceError::Saturated),
        (Corrected::Invalid, AccelReferenceError::Invalid),
        (
            Corrected::OutOfCorrectedDomain,
            AccelReferenceError::OutOfCorrectedDomain,
        ),
    ] {
        body.specific_force = status;
        assert_eq!(AccelReference::from_sample(&body), Err(error));
    }
}

#[test]
fn calibrated_mounted_force_and_large_corrected_domain() {
    let calibration = Calibration::IDENTITY.with_accel(
        AccelCalibration::new([-500_000, 500_000, -500_000], [1_100_000; 3]).unwrap(),
    );
    let mounting = Mounting::new([SignedAxis::PosY, SignedAxis::NegX, SignedAxis::PosZ]).unwrap();
    let body =
        calibration.correct_and_mount(&sample([16_000_000, -16_000_000, 16_000_000]), mounting);
    let r = AccelReference::from_sample(&body).unwrap();
    // Independent explicit body vector after calibration and rotation.
    let expected = [-18_150_000.0_f64, -18_150_000.0, 18_150_000.0];
    assert_eq!(r.norm_ug(), norm(expected).floor() as u32);
    assert_eq!(r.norm_score_q16(), 0);
    let q = r.up().q30().map(|v| f64::from(v) / Q30);
    let true_up = expected.map(|v| v / norm(expected));
    assert!(
        norm(cross(q, true_up))
            .atan2(dot(q, true_up))
            .to_degrees()
            <= 0.002
    );
}

#[test]
fn reference_is_not_fusion_or_acceleration_compensation() {
    let mut source = sample([300_000, 0, 1_000_000]);
    source.acceleration_aid = AccelerationAid::Available(
        AccelerationHint::new(
            [300_000, 0, 0],
            TIME,
            AccelerationSource::IndependentlyObserved,
            0,
        )
        .unwrap(),
    );
    let body: BodySample = Calibration::IDENTITY.correct_and_mount(&source, Mounting::IDENTITY);
    let r = AccelReference::from_sample(&body).unwrap();
    assert_eq!(r, reference([300_000, 0, 1_000_000]).unwrap());
    assert_eq!(r.norm_score_q16(), 65_536);
    assert!(r.pitch_mdeg().unwrap() < -16_000);
    // Unit norm can also represent a false apparent direction.
    let false_gravity = reference([342_020, 0, 939_693]).unwrap();
    assert_eq!(false_gravity.norm_score_q16(), 65_536);
    assert!((false_gravity.pitch_mdeg().unwrap() + 20_000).abs() <= 2);
}
