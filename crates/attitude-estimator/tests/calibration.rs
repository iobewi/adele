//! ATT-03 known calibration: C01-C07 and C11, against independent oracles.
//!
//! Oracles never call production arithmetic: an f64 oracle (exact here, all
//! products < 2^53 and halves representable) and an i128 floor-based oracle.

use attitude_estimator::{
    AccelCalibration, AccelerationAid, AngularVelocity, Calibration, CalibrationError, Corrected,
    GyroCalibration, InertialSample, Measurement, Mounting, SampleTime, SignedAxis, SpecificForce,
    MAX_ACCEL_OFFSET_UG, MAX_ANGULAR_RATE_MDEG_S, MAX_GYRO_OFFSET_MDEG_S, MAX_SCALE_PPM,
    MAX_SPECIFIC_FORCE_UG, MIN_SCALE_PPM, NOMINAL_SCALE_PPM,
};

/// Deterministic xorshift64* generator; no external dependency.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn range(&mut self, low: i32, high: i32) -> i32 {
        let span = (i64::from(high) - i64::from(low) + 1) as u64;
        (i64::from(low) + (self.next() % span) as i64) as i32
    }
}

/// f64 oracle: round half away from zero is f64::round.
fn oracle_f64(raw: i32, offset: i32, scale: i32) -> i64 {
    let product = (f64::from(raw) - f64::from(offset)) * f64::from(scale);
    (product / 1e6).round() as i64
}

/// i128 oracle: sign(n) * floor((2|n| + d) / (2d)).
fn oracle_i128(raw: i32, offset: i32, scale: i32) -> i64 {
    let n = (i128::from(raw) - i128::from(offset)) * i128::from(scale);
    let d = 1_000_000_i128;
    let magnitude = (2 * n.abs() + d).div_euclid(2 * d);
    (n.signum() * magnitude) as i64
}

fn oracle(raw: [i32; 3], offsets: [i32; 3], scales: [i32; 3]) -> [i64; 3] {
    let mut out = [0; 3];
    for axis in 0..3 {
        let a = oracle_f64(raw[axis], offsets[axis], scales[axis]);
        let b = oracle_i128(raw[axis], offsets[axis], scales[axis]);
        assert_eq!(a, b, "oracles disagree");
        out[axis] = a;
    }
    out
}

/// Independent rotation-matrix row for a signed source axis.
fn row(axis: SignedAxis) -> [i64; 3] {
    match axis {
        SignedAxis::PosX => [1, 0, 0],
        SignedAxis::NegX => [-1, 0, 0],
        SignedAxis::PosY => [0, 1, 0],
        SignedAxis::NegY => [0, -1, 0],
        SignedAxis::PosZ => [0, 0, 1],
        SignedAxis::NegZ => [0, 0, -1],
    }
}

const AXES: [SignedAxis; 6] = [
    SignedAxis::PosX,
    SignedAxis::NegX,
    SignedAxis::PosY,
    SignedAxis::NegY,
    SignedAxis::PosZ,
    SignedAxis::NegZ,
];

fn proper_mountings() -> Vec<Mounting> {
    let mut all = Vec::new();
    for a in AXES {
        for b in AXES {
            for c in AXES {
                if let Ok(m) = Mounting::new([a, b, c]) {
                    all.push(m);
                }
            }
        }
    }
    assert_eq!(all.len(), 24);
    all
}

fn rotate(m: Mounting, v: [i64; 3]) -> [i64; 3] {
    m.axes()
        .map(|axis| (0..3).map(|i| row(axis)[i] * v[i]).sum::<i64>())
}

fn sample(accel: Measurement<SpecificForce>, gyro: Measurement<AngularVelocity>) -> InertialSample {
    InertialSample {
        sample_time: SampleTime::from_us(2_404),
        specific_force: accel,
        angular_velocity: gyro,
        acceleration_aid: AccelerationAid::Absent,
    }
}

fn force(v: [i32; 3]) -> SpecificForce {
    SpecificForce::from_ug(v).unwrap()
}
fn rate(v: [i32; 3]) -> AngularVelocity {
    AngularVelocity::from_mdeg_s(v).unwrap()
}

fn extreme_accel(r: &mut Rng) -> i32 {
    match r.next() % 4 {
        0 => [-MAX_SPECIFIC_FORCE_UG, -1, 0, 1, MAX_SPECIFIC_FORCE_UG][(r.next() % 5) as usize],
        1 => r.range(-2_000_000, 2_000_000),
        _ => r.range(-MAX_SPECIFIC_FORCE_UG, MAX_SPECIFIC_FORCE_UG),
    }
}
fn extreme_gyro(r: &mut Rng) -> i32 {
    match r.next() % 4 {
        0 => [-MAX_ANGULAR_RATE_MDEG_S, -1, 0, 1, MAX_ANGULAR_RATE_MDEG_S][(r.next() % 5) as usize],
        1 => r.range(-30_000, 30_000),
        _ => r.range(-MAX_ANGULAR_RATE_MDEG_S, MAX_ANGULAR_RATE_MDEG_S),
    }
}
fn scale(r: &mut Rng) -> i32 {
    match r.next() % 3 {
        0 => [MIN_SCALE_PPM, NOMINAL_SCALE_PPM, MAX_SCALE_PPM][(r.next() % 3) as usize],
        _ => r.range(MIN_SCALE_PPM, MAX_SCALE_PPM),
    }
}

#[test]
fn c01_identity_preserves_measurements_exactly() {
    let mut r = Rng(1);
    for _ in 0..20_000 {
        let a = [0; 3].map(|_| extreme_accel(&mut r));
        let g = [0; 3].map(|_| r.range(-1_150_000, 1_150_000));
        let c = Calibration::IDENTITY.correct(&sample(
            Measurement::Available(force(a)),
            Measurement::Available(rate(g)),
        ));
        assert_eq!(c.specific_force.available().unwrap().ug(), a);
        assert_eq!(c.angular_velocity.available().unwrap().mdeg_s(), g);
        let body = Calibration::IDENTITY.correct_and_mount(
            &sample(
                Measurement::Available(force(a)),
                Measurement::Available(rate(g)),
            ),
            Mounting::IDENTITY,
        );
        assert_eq!(body.specific_force.available().unwrap().ug(), a);
        assert_eq!(body.angular_velocity.available().unwrap().mdeg_s(), g);
    }
    assert_eq!(AccelCalibration::IDENTITY.offsets_ug(), [0; 3]);
    assert_eq!(AccelCalibration::IDENTITY.scales_ppm(), [1_000_000; 3]);
    assert_eq!(GyroCalibration::IDENTITY.offsets_mdeg_s(), [0; 3]);
    assert_eq!(GyroCalibration::IDENTITY.scales_ppm(), [1_000_000; 3]);
}

#[test]
fn c02_known_offsets_are_subtracted_exactly() {
    let mut r = Rng(2);
    for _ in 0..20_000 {
        let a = [0; 3].map(|_| extreme_accel(&mut r));
        let g = [0; 3].map(|_| r.range(-1_000_000, 1_000_000));
        let ao = [0; 3].map(|_| r.range(-MAX_ACCEL_OFFSET_UG, MAX_ACCEL_OFFSET_UG));
        let go = [0; 3].map(|_| r.range(-MAX_GYRO_OFFSET_MDEG_S, MAX_GYRO_OFFSET_MDEG_S));
        let cal = Calibration::new(
            AccelCalibration::new(ao, [NOMINAL_SCALE_PPM; 3]).unwrap(),
            GyroCalibration::new(go, [NOMINAL_SCALE_PPM; 3]).unwrap(),
        );
        let c = cal.correct(&sample(
            Measurement::Available(force(a)),
            Measurement::Available(rate(g)),
        ));
        let ea: Vec<i32> = (0..3).map(|i| a[i] - ao[i]).collect();
        let eg: Vec<i32> = (0..3).map(|i| g[i] - go[i]).collect();
        assert_eq!(c.specific_force.available().unwrap().ug().to_vec(), ea);
        assert_eq!(
            c.angular_velocity.available().unwrap().mdeg_s().to_vec(),
            eg
        );
    }
}

#[test]
fn c03_known_scales_match_independent_oracles() {
    let mut r = Rng(3);
    let mut checked = 0;
    for _ in 0..50_000 {
        let a = [0; 3].map(|_| extreme_accel(&mut r));
        let g = [0; 3].map(|_| extreme_gyro(&mut r));
        let ao = [0; 3].map(|_| r.range(-MAX_ACCEL_OFFSET_UG, MAX_ACCEL_OFFSET_UG));
        let go = [0; 3].map(|_| r.range(-MAX_GYRO_OFFSET_MDEG_S, MAX_GYRO_OFFSET_MDEG_S));
        let (as_, gs) = ([0; 3].map(|_| scale(&mut r)), [0; 3].map(|_| scale(&mut r)));
        let cal = Calibration::new(
            AccelCalibration::new(ao, as_).unwrap(),
            GyroCalibration::new(go, gs).unwrap(),
        );
        let c = cal.correct(&sample(
            Measurement::Available(force(a)),
            Measurement::Available(rate(g)),
        ));
        let ea = oracle(a, ao, as_);
        assert_eq!(
            c.specific_force.available().unwrap().ug().map(i64::from),
            ea
        );
        let eg = oracle(g, go, gs);
        let norm = eg
            .iter()
            .map(|v| i128::from(*v) * i128::from(*v))
            .sum::<i128>();
        if norm <= 2_000_000_i128 * 2_000_000 {
            assert_eq!(
                c.angular_velocity
                    .available()
                    .unwrap()
                    .mdeg_s()
                    .map(i64::from),
                eg
            );
            checked += 1;
        } else {
            assert_eq!(c.angular_velocity, Corrected::OutOfCorrectedDomain);
        }
    }
    assert!(checked > 10_000);
}

#[test]
fn c04_signed_rounding_is_nearest_ties_away_from_zero() {
    // (raw - offset) * scale / 1e6 with exact halves and near-halves.
    let cases = [
        (5, 0, 900_000, 5),     // 4.5 -> 5
        (-5, 0, 900_000, -5),   // -4.5 -> -5
        (15, 0, 1_100_000, 17), // 16.5 -> 17
        (-15, 0, 1_100_000, -17),
        (1, 0, 1_100_000, 1), // 1.1 -> 1
        (-1, 0, 1_100_000, -1),
        (1, 0, 900_000, 1), // 0.9 -> 1
        (-1, 0, 900_000, -1),
        (0, 5, 900_000, -5), // offset makes the operand negative
        (0, -5, 900_000, 5),
        (3, 0, 950_001, 3),     // 2.850003
        (7, 0, 1_071_429, 8),   // 7.500003 -> 8
        (-7, 0, 1_071_428, -7), // -7.499996 -> -7
    ];
    for (raw, offset, scale_ppm, expected) in cases {
        assert_eq!(
            oracle(raw_vec(raw), [offset; 3], [scale_ppm; 3])[0],
            expected
        );
        let accel = AccelCalibration::new([offset; 3], [scale_ppm; 3]).unwrap();
        assert_eq!(
            accel.correct(force([raw; 3])).unwrap().ug(),
            [expected as i32; 3]
        );
        let gyro = GyroCalibration::new([offset; 3], [scale_ppm; 3]).unwrap();
        assert_eq!(
            gyro.correct(rate([raw; 3])).unwrap().mdeg_s(),
            [expected as i32; 3]
        );
    }
}

fn raw_vec(raw: i32) -> [i32; 3] {
    [raw; 3]
}

#[test]
fn c05_extreme_values_neither_overflow_nor_panic() {
    let accel_raw = [-MAX_SPECIFIC_FORCE_UG, -1, 0, 1, MAX_SPECIFIC_FORCE_UG];
    let gyro_raw = [-MAX_ANGULAR_RATE_MDEG_S, -1, 0, 1, MAX_ANGULAR_RATE_MDEG_S];
    let scales = [MIN_SCALE_PPM, NOMINAL_SCALE_PPM, MAX_SCALE_PPM];
    let mut cases = 0;
    for &x in &accel_raw {
        for &o in &[-MAX_ACCEL_OFFSET_UG, 0, MAX_ACCEL_OFFSET_UG] {
            for &s in &scales {
                let cal = AccelCalibration::new([o; 3], [s; 3]).unwrap();
                // |corrected| <= 16.5e6 * 1.1 = 18.15e6 < 20e6: always available.
                let c = cal.correct(force([x, -x, 0])).unwrap().ug();
                assert_eq!(c[0] as i64, oracle_f64(x, o, s));
                cases += 1;
            }
        }
    }
    for &x in &gyro_raw {
        for &o in &[-MAX_GYRO_OFFSET_MDEG_S, 0, MAX_GYRO_OFFSET_MDEG_S] {
            for &s in &scales {
                let cal = GyroCalibration::new([o; 3], [s; 3]).unwrap();
                let single = cal.correct(rate([x, 0, 0]));
                let value = oracle_f64(x, o, s);
                let others = oracle_f64(0, o, s);
                let norm2 = value * value + 2 * others * others;
                assert_eq!(single.is_some(), norm2 <= 4_000_000_000_000);
                let _ = cal.correct(rate([x, x, x]));
                cases += 1;
            }
        }
    }
    assert_eq!(cases, 90);
    // Corrected gyro domain is a vector norm, not a per-axis limit.
    let unit = GyroCalibration::IDENTITY;
    assert!(unit.correct(rate([2_000_000, 0, 0])).is_some());
    assert!(unit.correct(rate([1_200_000, 1_600_000, 0])).is_some()); // norm exactly 2e6
    assert!(unit.correct(rate([1_200_000, 1_600_001, 0])).is_none());
    assert!(unit.correct(rate([1_500_000, 1_500_000, 0])).is_none()); // axes < 2e6
    let s = sample(
        Measurement::Available(force([0; 3])),
        Measurement::Available(rate([1_500_000, -1_500_000, 0])),
    );
    let c = Calibration::IDENTITY.correct(&s);
    assert_eq!(c.angular_velocity, Corrected::OutOfCorrectedDomain);
    // A zero accelerometer vector remains representable after calibration.
    assert_eq!(c.specific_force.available().unwrap().ug(), [0; 3]);
}

#[test]
fn c06_invalid_parameters_are_rejected_atomically() {
    use CalibrationError::*;
    let accel_cases = [
        (
            [500_001, 0, 0],
            [NOMINAL_SCALE_PPM; 3],
            AccelOffsetOutOfRange,
        ),
        (
            [0, 0, -500_001],
            [NOMINAL_SCALE_PPM; 3],
            AccelOffsetOutOfRange,
        ),
        (
            [0; 3],
            [899_999, NOMINAL_SCALE_PPM, NOMINAL_SCALE_PPM],
            ScaleOutOfRange,
        ),
        (
            [0; 3],
            [NOMINAL_SCALE_PPM, 1_100_001, NOMINAL_SCALE_PPM],
            ScaleOutOfRange,
        ),
        (
            [0; 3],
            [NOMINAL_SCALE_PPM, NOMINAL_SCALE_PPM, 0],
            ScaleOutOfRange,
        ),
        (
            [0; 3],
            [NOMINAL_SCALE_PPM, NOMINAL_SCALE_PPM, -1_000_000],
            ScaleOutOfRange,
        ),
        (
            [i32::MIN, 0, 0],
            [NOMINAL_SCALE_PPM; 3],
            AccelOffsetOutOfRange,
        ),
    ];
    for (offsets, scales, error) in accel_cases {
        assert_eq!(AccelCalibration::new(offsets, scales), Err(error));
    }
    let gyro_cases = [
        ([20_001, 0, 0], [NOMINAL_SCALE_PPM; 3], GyroOffsetOutOfRange),
        (
            [0, -20_001, 0],
            [NOMINAL_SCALE_PPM; 3],
            GyroOffsetOutOfRange,
        ),
        ([0; 3], [MIN_SCALE_PPM - 1; 3], ScaleOutOfRange),
        ([0; 3], [MAX_SCALE_PPM + 1; 3], ScaleOutOfRange),
        (
            [i32::MAX, 0, 0],
            [NOMINAL_SCALE_PPM; 3],
            GyroOffsetOutOfRange,
        ),
    ];
    for (offsets, scales, error) in gyro_cases {
        assert_eq!(GyroCalibration::new(offsets, scales), Err(error));
    }
    // Inclusive boundaries are accepted.
    AccelCalibration::new(
        [500_000, -500_000, 0],
        [MIN_SCALE_PPM, MAX_SCALE_PPM, NOMINAL_SCALE_PPM],
    )
    .unwrap();
    GyroCalibration::new(
        [20_000, -20_000, 0],
        [MIN_SCALE_PPM, MAX_SCALE_PPM, NOMINAL_SCALE_PPM],
    )
    .unwrap();
    // Modifications validate the whole candidate; the original is untouched.
    let accel = AccelCalibration::new([10, 20, 30], [950_000, 1_000_000, 1_050_000]).unwrap();
    assert_eq!(
        accel.with_offsets_ug([1, 2, 500_001]),
        Err(AccelOffsetOutOfRange)
    );
    assert_eq!(
        accel.with_scales_ppm([950_000, 1, 1_000_000]),
        Err(ScaleOutOfRange)
    );
    assert_eq!(accel.offsets_ug(), [10, 20, 30]);
    assert_eq!(accel.scales_ppm(), [950_000, 1_000_000, 1_050_000]);
    let gyro = GyroCalibration::new([1, 2, 3], [990_000; 3]).unwrap();
    assert_eq!(
        gyro.with_offsets_mdeg_s([0, 0, 20_001]),
        Err(GyroOffsetOutOfRange)
    );
    assert_eq!(
        gyro.with_scales_ppm([990_000, 990_000, 1_100_001]),
        Err(ScaleOutOfRange)
    );
    assert_eq!(
        (gyro.offsets_mdeg_s(), gyro.scales_ppm()),
        ([1, 2, 3], [990_000; 3])
    );
    let ok = gyro.with_offsets_mdeg_s([4, 5, 6]).unwrap();
    assert_eq!(
        (ok.offsets_mdeg_s(), ok.scales_ppm()),
        ([4, 5, 6], [990_000; 3])
    );
}

#[test]
fn c07_calibration_precedes_mounting_for_all_24_mountings() {
    let mut r = Rng(7);
    let mountings = proper_mountings();
    let mut distinguished = 0;
    for _ in 0..500 {
        let a = [0; 3].map(|_| r.range(-15_000_000, 15_000_000));
        let g = [0; 3].map(|_| r.range(-1_000_000, 1_000_000));
        let ao = [0; 3].map(|_| r.range(-MAX_ACCEL_OFFSET_UG, MAX_ACCEL_OFFSET_UG));
        let go = [0; 3].map(|_| r.range(-MAX_GYRO_OFFSET_MDEG_S, MAX_GYRO_OFFSET_MDEG_S));
        let (as_, gs) = ([0; 3].map(|_| scale(&mut r)), [0; 3].map(|_| scale(&mut r)));
        let cal = Calibration::new(
            AccelCalibration::new(ao, as_).unwrap(),
            GyroCalibration::new(go, gs).unwrap(),
        );
        let s = sample(
            Measurement::Available(force(a)),
            Measurement::Available(rate(g)),
        );
        for &m in &mountings {
            let body = cal.correct_and_mount(&s, m);
            let ea = rotate(m, oracle(a, ao, as_));
            let eg = rotate(m, oracle(g, go, gs));
            assert_eq!(
                body.specific_force.available().unwrap().ug().map(i64::from),
                ea
            );
            assert_eq!(
                body.angular_velocity
                    .available()
                    .unwrap()
                    .mdeg_s()
                    .map(i64::from),
                eg
            );
            // The two-step public path agrees.
            assert_eq!(cal.correct(&s).to_body(m), body);
            // Mounting first, then the same per-axis calibration, is different
            // whenever the mounting moves axes with distinct parameters.
            let wrong = oracle(rotate(m, a.map(i64::from)).map(|v| v as i32), ao, as_);
            if wrong != ea {
                distinguished += 1;
            }
        }
    }
    assert!(distinguished > 10_000);
}

#[test]
fn c11_unavailable_measurements_are_never_replaced() {
    let cal = Calibration::new(
        AccelCalibration::new([1_000, -2_000, 3_000], [1_010_000; 3]).unwrap(),
        GyroCalibration::new([10, -20, 30], [990_000; 3]).unwrap(),
    );
    let mounting = Mounting::new([SignedAxis::PosY, SignedAxis::NegX, SignedAxis::PosZ]).unwrap();
    for (name, accel, gyro) in [
        ("missing", Measurement::Missing, Measurement::Missing),
        ("saturated", Measurement::Saturated, Measurement::Saturated),
        ("invalid", Measurement::Invalid, Measurement::Invalid),
    ] {
        // Unavailable accelerometer, available gyro.
        let s = sample(accel, Measurement::Available(rate([100, 200, 300])));
        let c = cal.correct(&s);
        assert_eq!(status(c.specific_force), name);
        assert_eq!(c.specific_force.available(), None);
        assert_eq!(status(c.angular_velocity), "available");
        let b = cal.correct_and_mount(&s, mounting);
        assert_eq!(status(b.specific_force), name);
        assert_eq!(status(b.angular_velocity), "available");
        // Available accelerometer, unavailable gyro.
        let s = sample(Measurement::Available(force([0, 0, 1_000_000])), gyro);
        let c = cal.correct(&s);
        assert_eq!(status(c.specific_force), "available");
        assert_eq!(status(c.angular_velocity), name);
        assert_eq!(c.angular_velocity.available(), None);
        assert_eq!(
            status(cal.correct_and_mount(&s, mounting).angular_velocity),
            name
        );
    }
    // The body-frame acceleration aid is carried unchanged.
    let hint = attitude_estimator::AccelerationHint::new(
        [1, 2, 3],
        SampleTime::from_us(2_404),
        attitude_estimator::AccelerationSource::CommandModel,
        10,
    )
    .unwrap();
    let mut s = sample(Measurement::Missing, Measurement::Missing);
    s.acceleration_aid = AccelerationAid::Available(hint);
    let body = cal.correct_and_mount(&s, mounting);
    assert_eq!(body.acceleration_aid, AccelerationAid::Available(hint));
    assert_eq!(body.sample_time, s.sample_time);
}

fn status<T>(c: Corrected<T>) -> &'static str {
    match c {
        Corrected::Available(_) => "available",
        Corrected::Missing => "missing",
        Corrected::Saturated => "saturated",
        Corrected::Invalid => "invalid",
        Corrected::OutOfCorrectedDomain => "out-of-domain",
    }
}
