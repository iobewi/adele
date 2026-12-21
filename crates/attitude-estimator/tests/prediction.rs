//! ATT-05: independent analytic rotation oracle on host only.
//! The oracle uses the physical integer rates and actual elapsed time,
//! not the production Q40 increment constant or Taylor recurrence.

use attitude_estimator::{
    AccelReference, AccelerationAid, AngularVelocity, BodyAngularVelocity, Calibration, Corrected,
    InertialSample, Measurement, Mounting, PredictionError, SampleTime, SignedAxis, SpecificForce,
    UpDirection,
};

const Q30: f64 = (1_u64 << 30) as f64;

fn sample(force: [i32; 3], rate: [i32; 3]) -> InertialSample {
    InertialSample {
        sample_time: SampleTime::from_us(2404),
        specific_force: Measurement::Available(SpecificForce::from_ug(force).unwrap()),
        angular_velocity: Measurement::Available(AngularVelocity::from_mdeg_s(rate).unwrap()),
        acceleration_aid: AccelerationAid::Absent,
    }
}

fn initial(force: [i32; 3]) -> UpDirection {
    let body = Calibration::IDENTITY.correct_and_mount(&sample(force, [0; 3]), Mounting::IDENTITY);
    AccelReference::from_sample(&body).unwrap().up()
}

fn gyro(rate: [i32; 3]) -> Corrected<BodyAngularVelocity> {
    Calibration::IDENTITY
        .correct_and_mount(&sample([0, 0, 1_000_000], rate), Mounting::IDENTITY)
        .angular_velocity
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(v: [f64; 3]) -> f64 {
    dot(v, v).sqrt()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(v: [f64; 3]) -> [f64; 3] {
    let magnitude = norm(v);
    v.map(|value| value / magnitude)
}

fn public_vector(up: UpDirection) -> [f64; 3] {
    up.q30().map(|value| f64::from(value) / Q30)
}

fn angle_deg(a: [f64; 3], b: [f64; 3]) -> f64 {
    norm(cross(a, b)).atan2(dot(a, b)).to_degrees()
}

// Rodrigues rotation with negative body-frame rotation angle. This is
// independent of the production polynomial, fixed-point scaling and sqrt.
fn rotate(v: [f64; 3], rate: [i32; 3], elapsed_us: u64) -> [f64; 3] {
    let w = rate.map(f64::from);
    let speed = norm(w);
    if speed == 0.0 {
        return v;
    }
    let axis = w.map(|value| value / speed);
    let angle = -(speed * elapsed_us as f64 / 1e9).to_radians();
    let (sin, cos) = angle.sin_cos();
    let projection = dot(axis, v);
    let tangent = cross(axis, v);
    core::array::from_fn(|i| v[i] * cos + tangent[i] * sin + axis[i] * projection * (1.0 - cos))
}

fn check_norm(up: UpDirection) {
    assert!((norm(public_vector(up)) - 1.0).abs() * Q30 <= 8.0);
}

#[test]
fn rejects_bad_intervals_and_each_gyro_status_transactionally() {
    let up = initial([123_456, -234_567, 987_654]);
    let exact = up;
    let valid = gyro([0, 1, 0]);
    for dt in [0, 1, 499, 10_001, u32::MAX] {
        assert_eq!(
            up.predict(valid, dt),
            Err(PredictionError::IntervalOutOfRange)
        );
    }
    for dt in [500, 999, 1000, 2404, 5000, 5001, 10_000] {
        assert!(up.predict(valid, dt).is_ok());
    }
    for (status, error) in [
        (Corrected::Missing, PredictionError::Missing),
        (Corrected::Saturated, PredictionError::Saturated),
        (Corrected::Invalid, PredictionError::Invalid),
        (
            Corrected::OutOfCorrectedDomain,
            PredictionError::OutOfCorrectedDomain,
        ),
        (
            gyro([2_000_000, 1, 0]),
            PredictionError::OutOfCorrectedDomain,
        ),
    ] {
        assert_eq!(up.predict(status, 2404), Err(error));
        assert_eq!(up, exact);
    }
}

#[test]
fn rotation_sign_zero_inverted_and_singular_geometry() {
    let upright = initial([0, 0, 1_000_000]);
    let positive_pitch = upright.predict(gyro([0, 2_000_000, 0]), 10_000).unwrap();
    let negative_pitch = upright.predict(gyro([0, -2_000_000, 0]), 10_000).unwrap();
    assert_eq!(positive_pitch.pitch_mdeg(), Ok(20_000));
    assert_eq!(negative_pitch.pitch_mdeg(), Ok(-20_000));
    assert!(positive_pitch.q30()[0] < 0);
    assert!(
        upright
            .predict(gyro([2_000_000, 0, 0]), 10_000)
            .unwrap()
            .q30()[1]
            > 0
    );
    assert_eq!(
        upright.predict(gyro([0, 0, 2_000_000]), 10_000),
        Ok(upright)
    );
    for force in [
        [0, 0, 1_000_000],
        [0, 0, -1_000_000],
        [1_000_000, 0, 0],
        [-1_000_000, 0, 0],
        [1_000_000, -500_000, 700_000],
    ] {
        let start = initial(force);
        let mut up = start;
        let zero = gyro([0; 3]);
        for _ in 0..1000 {
            up = up.predict(zero, 2404).unwrap();
        }
        check_norm(up);
        assert!(angle_deg(public_vector(start), public_vector(up)) < 0.000001);
        assert_eq!(start.upright_hemisphere(), up.upright_hemisphere());
        assert_eq!(start.pitch_mdeg(), up.pitch_mdeg());
    }
    let mut through_singular = upright;
    for _ in 0..9 {
        through_singular = through_singular
            .predict(gyro([0, 1_000_000, 0]), 10_000)
            .unwrap();
    }
    assert!(through_singular.pitch_mdeg().is_err());
    through_singular = through_singular
        .predict(gyro([0, 2_000_000, 0]), 10_000)
        .unwrap();
    assert!(!through_singular.upright_hemisphere());
    assert!(through_singular.pitch_mdeg().is_ok());
}

#[test]
fn mounted_calibrated_current_gyro_is_consumed_not_source_or_accel() {
    use attitude_estimator::GyroCalibration;
    let calibration = Calibration::IDENTITY.with_gyro(
        GyroCalibration::new([2_000, -10_000, 5_000], [1_100_000, 900_000, 1_000_000]).unwrap(),
    );
    let mounting = Mounting::new([SignedAxis::PosY, SignedAxis::NegX, SignedAxis::PosZ]).unwrap();
    let body = calibration.correct_and_mount(
        &sample([0, 0, 1_000_000], [102_000, -210_000, 55_000]),
        mounting,
    );
    let expected_rate = [-180_000, -110_000, 50_000];
    assert_eq!(
        body.angular_velocity.available().unwrap().mdeg_s(),
        expected_rate
    );
    let up = initial([234_567, -345_678, 876_543]);
    let expected = rotate(public_vector(up), expected_rate, 2404);
    let result = up.predict(body.angular_velocity, 2404).unwrap();
    assert!(angle_deg(expected, public_vector(result)) <= 0.001);
}

#[test]
fn n4_single_step_against_analytic_rotation() {
    let starts = [
        [0, 0, 1_000_000],
        [0, 0, -1_000_000],
        [1_000_000, 0, 0],
        [0, -1_000_000, 0],
        [123_456, -234_567, 987_654],
    ];
    let rates = [
        [1_000, 0, 0],
        [0, -1_000, 0],
        [0, 0, 1_000],
        [0, 0, -2_000_000],
        [2_000_000, 0, 0],
        [0, -2_000_000, 0],
        [-1_200_000, 1_600_000, 0],
        [1_154_700, -1_154_700, 1_154_700],
        [-10_000, 20_000, -30_000],
        [0; 3],
    ];
    let mut max_error: f64 = 0.0;
    for force in starts {
        let up = initial(force);
        let truth = normalize(force.map(f64::from));
        for rate in rates {
            for dt in [500, 999, 2404, 5000, 5001, 9999, 10_000] {
                let actual = up.predict(gyro(rate), dt).unwrap();
                check_norm(actual);
                max_error = max_error.max(angle_deg(
                    rotate(truth, rate, u64::from(dt)),
                    public_vector(actual),
                ));
            }
        }
    }

    // Repeatable dense randomized domain, with signed mixed rates and a
    // different direction/interval per case. Reject generated over-norm
    // rates rather than silently clip any accepted sample.
    let mut seed = 0x1234_5678_u32;
    let mut random = || {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        seed
    };
    let mut count = 0;
    while count < 10_000 {
        let force = core::array::from_fn(|_| (random() % 2_000_001) as i32 - 1_000_000);
        if norm(force.map(f64::from)) < 250_000.0 {
            continue;
        }
        let rate = core::array::from_fn(|_| (random() % 4_000_001) as i32 - 2_000_000);
        let input = gyro(rate);
        if input.available().is_none() {
            continue;
        }
        let dt = 500 + random() % 9501;
        let actual = initial(force).predict(input, dt).unwrap();
        check_norm(actual);
        max_error = max_error.max(angle_deg(
            rotate(normalize(force.map(f64::from)), rate, u64::from(dt)),
            public_vector(actual),
        ));
        count += 1;
    }
    eprintln!("N4 single-step max = {max_error:.12} deg; random cases = {count}");
    assert!(max_error <= 0.001, "N4 max: {max_error}");
}

#[test]
fn n4_sixty_seconds_max_rate_sparse_and_jitter() {
    let rates = [
        [2_000_000, 0, 0],
        [0, -2_000_000, 0],
        [0, 0, 2_000_000],
        [1_200_000, -1_600_000, 0],
        [-1_154_700, 1_154_700, 1_154_700],
    ];
    let force = [123_456, -234_567, 987_654];
    let truth = normalize(force.map(f64::from));
    let mut max_error: f64 = 0.0;
    for rate in rates {
        for schedule in [&[10_000][..], &[500, 2404, 5001, 9999, 8500][..]] {
            let input = gyro(rate);
            let mut up = initial(force);
            let mut elapsed = 0_u64;
            let mut i = 0;
            // Evaluate the analytic oracle at the true final timestamp.
            while elapsed < 60_000_000 {
                let dt = schedule[i % schedule.len()];
                up = up.predict(input, dt).unwrap();
                elapsed += u64::from(dt);
                i += 1;
                check_norm(up);
                max_error =
                    max_error.max(angle_deg(rotate(truth, rate, elapsed), public_vector(up)));
            }
        }
    }
    eprintln!("N4 60s max = {max_error:.12} deg");
    assert!(max_error <= 1.0, "N4 cumulative max: {max_error}");
}

#[test]
fn n4_variable_rate_jitter_matches_independent_matrix_recurrence() {
    let force = [-234_567, 345_678, 876_543];
    let mut up = initial(force);
    let mut truth = normalize(force.map(f64::from));
    let rates = [
        [1_200_000, 1_600_000, 0],
        [-800_000, 0, -1_800_000],
        [1, -1, 1],
        [0; 3],
    ];
    let dt = [500, 2404, 10_000, 1750, 5001];
    let mut max_error: f64 = 0.0;
    for i in 0..10_000 {
        let rate = rates[i % rates.len()];
        let delta = dt[i % dt.len()];
        up = up.predict(gyro(rate), delta).unwrap();
        truth = rotate(truth, rate, u64::from(delta));
        max_error = max_error.max(angle_deg(truth, public_vector(up)));
        check_norm(up);
    }
    eprintln!("N4 variable-rate max = {max_error:.12} deg");
    assert!(max_error <= 1.0);
}

#[test]
fn n5_slow_rotation_sixty_seconds_all_axes_and_mixed() {
    // All signed axes and all mixed-axis sign combinations, including a
    // nearly axis-aligned orientation that exposes Q30 state feedback.
    let rates = [
        [1, 0, 0],
        [-1, 0, 0],
        [0, 1, 0],
        [0, -1, 0],
        [0, 0, 1],
        [0, 0, -1],
        [1, 1, 1],
        [1, 1, -1],
        [1, -1, 1],
        [1, -1, -1],
        [-1, 1, 1],
        [-1, 1, -1],
        [-1, -1, 1],
        [-1, -1, -1],
    ];
    let mut max_error: f64 = 0.0;
    let mut max_change_error: f64 = 0.0;
    for rate in rates {
        let input = gyro(rate);
        for schedule in [&[500][..], &[2404][..], &[500, 1001, 2404, 3499, 9999][..]] {
            let force = [123_456, -234_567, 987_654];
            let truth = normalize(force.map(f64::from));
            let mut up = initial(force);
            let mut elapsed = 0_u64;
            let mut i = 0;
            while elapsed < 60_000_000 {
                let dt = schedule[i % schedule.len()];
                up = up.predict(input, dt).unwrap();
                elapsed += u64::from(dt);
                i += 1;
            }
            let expected = rotate(truth, rate, elapsed);
            let actual = public_vector(up);
            let error = angle_deg(expected, actual) * 1000.0;
            let expected_change = angle_deg(truth, expected);
            let actual_change = angle_deg(truth, actual);
            let change_error = (actual_change - expected_change).abs() * 1000.0;
            max_error = max_error.max(error);
            max_change_error = max_change_error.max(change_error);
            check_norm(up);
            assert!(error <= 2.0, "N5 {rate:?} {schedule:?}: {error} mdeg");
            assert!(change_error <= 2.0);
            assert!(actual_change > 0.0, "N5 systematic zeroing");
        }
    }

    // Pure pitch and the worst-case 500-us interval directly reproduce
    // the historical Q30 rounding defect; the analytic result is +/-60 mdeg.
    for sign in [-1, 1] {
        let input = gyro([0, sign, 0]);
        let mut up = initial([0, 0, 1_000_000]);
        for _ in 0..120_000 {
            up = up.predict(input, 500).unwrap();
        }
        let expected = rotate([0.0, 0.0, 1.0], [0, sign, 0], 60_000_000);
        let error = angle_deg(expected, public_vector(up)) * 1000.0;
        max_error = max_error.max(error);
        assert!(error <= 2.0, "N5 pure pitch: {error} mdeg");
        assert_eq!(up.pitch_mdeg(), Ok(sign * 60));
    }
    eprintln!("N5 max direction = {max_error:.12} mdeg, max change = {max_change_error:.12} mdeg");
}
