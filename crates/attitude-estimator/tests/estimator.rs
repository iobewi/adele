//! ATT-07 lifecycle qualification: public interface, independent timestamp and
//! physical-rate oracles. No motor or controller authorization.
use attitude_estimator::*;

fn sample(t: u64, force: [i32; 3], rate: [i32; 3]) -> InertialSample {
    InertialSample {
        sample_time: SampleTime::from_us(t),
        specific_force: Measurement::Available(SpecificForce::from_ug(force).unwrap()),
        angular_velocity: Measurement::Available(AngularVelocity::from_mdeg_s(rate).unwrap()),
        acceleration_aid: AccelerationAid::Absent,
    }
}
fn good(t: u64) -> InertialSample {
    sample(t, [0, 0, 1_000_000], [0; 3])
}
fn bad(t: u64) -> InertialSample {
    let mut s = good(t);
    s.specific_force = Measurement::Missing;
    s
}
fn assert_immobile() -> ImmobilizationAssertion {
    ImmobilizationAssertion::caller_asserts_physical_immobilization()
}
fn config(b: Option<(u32, u32)>) -> EstimatorConfig {
    EstimatorConfig {
        qualified_gyro_bounds: b.map(|(b, a)| QualifiedGyroBounds::new(b, a).unwrap()),
        ..Default::default()
    }
}
fn estimator(config: EstimatorConfig) -> AttitudeEstimator {
    AttitudeEstimator::new(config, Calibration::IDENTITY, Mounting::IDENTITY)
}
fn initialized(config: EstimatorConfig) -> (AttitudeEstimator, u64) {
    let mut e = estimator(config);
    assert!(e.begin_initialization(assert_immobile()));
    for t in (0..=200_000).step_by(5000) {
        let expected = if t == 200_000 {
            EstimatorUpdate::Accepted(EstimatorState::Valid)
        } else {
            EstimatorUpdate::Initializing
        };
        assert_eq!(
            e.initialize_sample(&good(t), Immobility::Maintained),
            expected
        );
    }
    assert_eq!(e.snapshot().sample_time, Some(SampleTime::from_us(200_000)));
    (e, 200_000)
}
fn accepted(e: &mut AttitudeEstimator, s: InertialSample, state: EstimatorState) {
    assert_eq!(
        e.update(&s),
        EstimatorUpdate::Accepted(state),
        "t={}",
        s.sample_time.us()
    );
}
fn assert_retained(old: AttitudeSnapshot, new: AttitudeSnapshot) {
    assert_eq!(old.sample_time, new.sample_time);
    assert_eq!(old.up_q30, new.up_q30);
    assert_eq!(old.pitch_and_rate, new.pitch_and_rate);
    assert_eq!(old.corrected_gyro_mdeg_s, new.corrected_gyro_mdeg_s);
    assert_eq!(old.raw_score_q16, new.raw_score_q16);
    assert_eq!(old.effective_score_q16, new.effective_score_q16);
}
#[test]
fn initialization_mean_and_no_retroactive_readiness() {
    let mut e = estimator(EstimatorConfig {
        timing: EstimatorTiming::new(500, 5000, 10000).unwrap(),
        ..Default::default()
    });
    assert_eq!(e.update(&good(0)), EstimatorUpdate::NotReady);
    assert_eq!(
        e.initialize_sample(&good(0), Immobility::Maintained),
        EstimatorUpdate::NotReady
    );
    assert!(e.begin_initialization(assert_immobile()));
    assert!(!e.begin_initialization(assert_immobile()));
    for i in 0..=400 {
        let f = if i <= 200 { 10_000 } else { 20_000 };
        let expected = if i == 400 {
            EstimatorUpdate::Accepted(EstimatorState::Valid)
        } else {
            EstimatorUpdate::Initializing
        };
        assert_eq!(
            e.initialize_sample(
                &sample(i * 500, [f, 0, 1_000_000], [0; 3]),
                Immobility::Maintained
            ),
            expected
        );
        if i < 400 {
            assert_eq!(e.snapshot().up_q30, None);
        }
    }
    let body = Calibration::IDENTITY.correct_and_mount(
        &sample(200_000, [14_988, 0, 1_000_000], [0; 3]),
        Mounting::IDENTITY,
    );
    let expected = AccelReference::from_sample(&body).unwrap().up().q30();
    assert_eq!(e.snapshot().up_q30, Some(expected));
    assert!(!e.snapshot().reference_ready);
    for t in (205_000..=400_000).step_by(5000) {
        accepted(&mut e, good(t), EstimatorState::Valid);
        assert_eq!(e.snapshot().reference_ready, t == 400_000);
    }
}
#[test]
fn initialization_rejections_and_reset() {
    let cases = [
        (
            sample(5000, [0, 0, 1_000_000], [2001, 0, 0]),
            Immobility::Maintained,
            InitializationRejection::GyroNorm,
        ),
        (
            sample(5000, [0, 0, 1_050_001], [0; 3]),
            Immobility::Maintained,
            InitializationRejection::AccelNorm,
        ),
        (
            sample(5000, [30_001, 0, 1_000_000], [0; 3]),
            Immobility::Maintained,
            InitializationRejection::AccelRange,
        ),
        (
            bad(5000),
            Immobility::Maintained,
            InitializationRejection::AccelUnavailable(Unavailable::Missing),
        ),
        (
            good(5000),
            Immobility::Interrupted,
            InitializationRejection::ImmobilizationInterrupted,
        ),
        (
            good(5001),
            Immobility::Maintained,
            InitializationRejection::Interval,
        ),
        (
            good(0),
            Immobility::Maintained,
            InitializationRejection::Interval,
        ),
    ];
    for (s, imm, reason) in cases {
        let mut e = estimator(config(None));
        e.begin_initialization(assert_immobile());
        e.initialize_sample(&good(0), Immobility::Maintained);
        assert_eq!(
            e.initialize_sample(&s, imm),
            EstimatorUpdate::InitializationRejected(reason)
        );
        assert_eq!(e.state(), EstimatorState::Uninitialized);
        assert_eq!(e.snapshot().up_q30, None);
        assert!(e.begin_initialization(assert_immobile()));
        assert_eq!(
            e.initialize_sample(&good(100_000), Immobility::Maintained),
            EstimatorUpdate::Initializing
        );
    }
    let (mut e, _) = initialized(config(None));
    e.replace_calibration(Calibration::IDENTITY);
    assert_eq!(e.state(), EstimatorState::Invalid);
    assert_eq!(e.snapshot().fault, Some(EstimatorFault::CalibrationChanged));
    assert_eq!(e.snapshot().up_q30, None);
    assert!(!e.begin_initialization(assert_immobile()));
    e.reset();
    assert_eq!(e.state(), EstimatorState::Uninitialized);
    assert!(e.begin_initialization(assert_immobile()));
}
#[test]
fn timing_drops_freshness_and_transactional_gyro_faults() {
    let (mut e, t) = initialized(config(None));
    let before = e.snapshot();
    assert_eq!(
        e.update(&good(t)),
        EstimatorUpdate::Dropped(DroppedSample::Duplicate)
    );
    assert_eq!(
        e.update(&good(t + 999)),
        EstimatorUpdate::Dropped(DroppedSample::TooSoon)
    );
    assert_eq!(before, e.snapshot());
    assert!(before.is_fresh(SampleTime::from_us(t + 5000), 5000));
    assert!(!before.is_fresh(SampleTime::from_us(t + 5001), 5000));
    assert!(!before.is_fresh(SampleTime::from_us(t - 1), 5000));
    accepted(&mut e, good(t + 1000), EstimatorState::Valid);
    for (status, reason) in [
        (Measurement::Missing, Unavailable::Missing),
        (Measurement::Invalid, Unavailable::Invalid),
        (Measurement::Saturated, Unavailable::Saturated),
    ] {
        let (mut e, t) = initialized(config(None));
        let before = e.snapshot();
        let mut s = good(t + 1);
        s.angular_velocity = status;
        assert_eq!(
            e.update(&s),
            EstimatorUpdate::Fault(EstimatorFault::GyroUnavailable(reason))
        );
        assert_retained(before, e.snapshot());
        assert_eq!(e.state(), EstimatorState::Invalid);
        assert!(!e.snapshot().is_fresh(SampleTime::from_us(t + 1), 10000));
        assert_eq!(
            e.update(&good(t + 5000)),
            EstimatorUpdate::Fault(EstimatorFault::GyroUnavailable(reason))
        );
    }
    for (gap, fault) in [
        (0_u64, EstimatorFault::ClockRegression),
        (5001, EstimatorFault::ExceptionalGapUnqualified),
        (10001, EstimatorFault::GapTooLong),
    ] {
        let (mut e, t) = initialized(config(None));
        let s = good(if gap == 0 { t - 1 } else { t + gap });
        let before = e.snapshot();
        assert_eq!(e.update(&s), EstimatorUpdate::Fault(fault));
        assert_retained(before, e.snapshot());
    }
}
#[test]
fn exceptional_interval_charges_hold_error_and_skips_reference() {
    let (mut e, t) = initialized(config(Some((1000, 100_000))));
    accepted(&mut e, good(t + 10_000), EstimatorState::GyroOnly);
    let s = e.snapshot();
    assert_eq!(s.reference, Some(ReferenceStatus::ExceptionalInterval));
    assert_eq!(s.hint_status, None);
    assert_eq!(s.raw_score_q16, 0);
    assert_eq!(s.effective_score_q16, 0);
    assert_eq!(s.gyro_only_elapsed_us, Some(10_000));
    // 0.01 deg bias + 0.005 deg hold + 0.001 deg numeric.
    assert_eq!(s.gyro_only_error_udeg, Some(16_000));
    assert!(s.gyro_only_budget_available);
    assert!(!s.reference_ready);
    let (mut e, t) = initialized(config(None));
    accepted(&mut e, bad(t + 5000), EstimatorState::GyroOnly);
    assert!(!e.snapshot().gyro_only_budget_available);
    assert_eq!(e.snapshot().gyro_only_error_udeg, None);
}
#[test]
fn episode_deadline_exact_and_no_late_recovery() {
    for expire in [500_000, 501_000] {
        let (mut e, t) = initialized(config(Some((0, 0))));
        for dt in (1000..=499_000).step_by(1000) {
            accepted(&mut e, bad(t + dt), EstimatorState::GyroOnly);
        }
        let before = e.snapshot();
        assert_eq!(before.gyro_only_remaining_us, Some(1000));
        assert_eq!(
            e.update(&good(t + expire)),
            EstimatorUpdate::Fault(EstimatorFault::GyroOnlyTimeout)
        );
        assert_retained(before, e.snapshot());
        assert!(!e.snapshot().gyro_only_budget_available);
    }
    // A reference first acceptable at 450 ms reaches 50 ms confirmation
    // exactly at the old deadline. Timeout wins, even on a good sample.
    let (mut e, t) = initialized(config(Some((0, 0))));
    for dt in (5000..450_000).step_by(5000) {
        accepted(&mut e, bad(t + dt), EstimatorState::GyroOnly);
    }
    for dt in (450_000..500_000).step_by(5000) {
        accepted(&mut e, good(t + dt), EstimatorState::GyroOnly);
    }
    assert_eq!(e.snapshot().recovery_confirmation_us, 45_000);
    assert_eq!(
        e.update(&good(t + 500_000)),
        EstimatorUpdate::Fault(EstimatorFault::GyroOnlyTimeout)
    );
}
#[test]
fn drift_budget_expires_before_time() {
    let (mut e, t) = initialized(config(Some((2000, 0))));
    for k in 1..=366 {
        accepted(&mut e, bad(t + k * 1000), EstimatorState::GyroOnly);
        assert_eq!(e.snapshot().gyro_only_error_udeg, Some(k * 3000));
    }
    let before = e.snapshot();
    assert_eq!(
        e.update(&bad(t + 367_000)),
        EstimatorUpdate::Fault(EstimatorFault::GyroOnlyErrorBudget)
    );
    assert_retained(before, e.snapshot());
}
fn recovering() -> (AttitudeEstimator, u64) {
    let (mut e, t) = initialized(config(Some((0, 0))));
    accepted(&mut e, bad(t + 5000), EstimatorState::GyroOnly);
    for dt in (10_000..60_000).step_by(5000) {
        accepted(&mut e, good(t + dt), EstimatorState::GyroOnly);
        assert_eq!(e.snapshot().effective_score_q16, 0);
        assert_eq!(e.snapshot().recovery_confirmation_us, dt - 10_000);
    }
    accepted(&mut e, good(t + 60_000), EstimatorState::Valid);
    assert_eq!(e.snapshot().effective_score_q16, 0);
    (e, t)
}
#[test]
fn recovery_ramp_requalification_and_no_episode_renewal() {
    let (mut e, t) = recovering();
    for dt in (65_000..=510_000).step_by(5000) {
        accepted(&mut e, good(t + dt), EstimatorState::Valid);
        let snap = e.snapshot();
        assert_eq!(
            snap.effective_score_q16,
            ((dt - 60_000) * 65536 / 500_000) as u32
        );
        assert_eq!(snap.reference_ready, dt == 510_000);
        if dt < 510_000 {
            assert_eq!(snap.gyro_only_elapsed_us, Some(dt));
        }
    }
    assert_eq!(e.snapshot().gyro_only_elapsed_us, None);
    accepted(&mut e, bad(t + 515_000), EstimatorState::GyroOnly);
    assert_eq!(e.snapshot().gyro_only_elapsed_us, Some(5000));

    let (mut e, t) = recovering();
    for dt in (65_000..=500_000).step_by(5000) {
        accepted(&mut e, good(t + dt), EstimatorState::Valid);
    }
    let before = e.snapshot();
    assert!(!before.reference_ready);
    assert_eq!(before.gyro_only_remaining_us, Some(0));
    assert_eq!(
        e.update(&bad(t + 505_000)),
        EstimatorUpdate::Fault(EstimatorFault::GyroOnlyTimeout)
    );
    assert_retained(before, e.snapshot());
}
#[test]
fn interrupted_confirmation_does_not_refresh_budget() {
    let (mut e, t) = initialized(config(Some((0, 0))));
    accepted(&mut e, bad(t + 5000), EstimatorState::GyroOnly);
    for dt in (10_000..500_000).step_by(5000) {
        let s = if dt % 50_000 == 0 {
            bad(t + dt)
        } else {
            good(t + dt)
        };
        accepted(&mut e, s, EstimatorState::GyroOnly);
        let snap = e.snapshot();
        assert_eq!(snap.gyro_only_elapsed_us, Some(dt));
        assert_eq!(snap.effective_score_q16, 0);
    }
    assert_eq!(
        e.update(&good(t + 500_000)),
        EstimatorUpdate::Fault(EstimatorFault::GyroOnlyTimeout)
    );
}
#[test]
fn raw_confidence_decreases_immediately_and_exceptional_interrupts() {
    let (mut e, t) = initialized(config(Some((0, 0))));
    accepted(
        &mut e,
        sample(t + 5000, [0, 0, 1_075_000], [0; 3]),
        EstimatorState::Valid,
    );
    assert_eq!(e.snapshot().raw_score_q16, 49_152);
    assert_eq!(e.snapshot().effective_score_q16, 49_152);
    accepted(
        &mut e,
        sample(t + 10_000, [0, 0, 1_100_001], [0; 3]),
        EstimatorState::GyroOnly,
    );
    accepted(&mut e, good(t + 15_000), EstimatorState::GyroOnly);
    accepted(&mut e, good(t + 25_000), EstimatorState::GyroOnly);
    assert_eq!(e.snapshot().recovery_confirmation_us, 0);
    assert_eq!(e.snapshot().gyro_only_elapsed_us, Some(20_000));
}
#[test]
fn clock_near_u64_max_and_config_bounds() {
    assert!(EstimatorTiming::new(499, 5000, 10000).is_err());
    assert!(EstimatorTiming::new(500, 5001, 10000).is_err());
    assert!(EstimatorTiming::new(1000, 5000, 10001).is_err());
    assert!(EstimatorTiming::new(3000, 2000, 5000).is_err());
    assert!(QualifiedGyroBounds::new(2001, 0).is_err());
    let mut e = estimator(config(None));
    e.begin_initialization(assert_immobile());
    let start = u64::MAX - 200_000;
    for d in (0..=200_000).step_by(5000) {
        e.initialize_sample(&good(start + d), Immobility::Maintained);
    }
    assert_eq!(
        e.snapshot().sample_time,
        Some(SampleTime::from_us(u64::MAX))
    );
    assert_eq!(
        e.update(&good(0)),
        EstimatorUpdate::Fault(EstimatorFault::ClockRegression)
    );
}
#[test]
fn projected_rate_matches_physical_oracle_and_pitch_contract() {
    let mut seed = 42_u64;
    let mut max_error = 0_f64;
    for _ in 0..20_000 {
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((seed >> 32) % 2_000_001) as i32 - 1_000_000
        };
        let f = [next(), next(), next()];
        let rate = [next(), next(), next()];
        let body = Calibration::IDENTITY.correct_and_mount(&sample(0, f, rate), Mounting::IDENTITY);
        let Ok(reference) = AccelReference::from_sample(&body) else {
            continue;
        };
        let up = reference.up();
        let gyro = body.angular_velocity.available().unwrap();
        let actual = up.pitch_and_rate(gyro);
        assert_eq!(actual.map(|v| v.0), up.pitch_mdeg());
        if let Ok((_, r)) = actual {
            let [_, y, z] = f.map(f64::from);
            let [_, wy, wz] = rate.map(f64::from);
            let expected = (wy * z - wz * y) / (y * y + z * z).sqrt();
            max_error = max_error.max((f64::from(r) - expected).abs());
        }
    }
    assert!(max_error <= 1.0, "max error {max_error} mdeg/s");
    for f in [
        [1_000_000, 0, 0],
        [-1_000_000, 0, 0],
        [0, 0, -1_000_000],
        [0, 0, 1_000_000],
    ] {
        let body = Calibration::IDENTITY
            .correct_and_mount(&sample(0, f, [0, 45_000, 0]), Mounting::IDENTITY);
        let up = AccelReference::from_sample(&body).unwrap().up();
        let r = up.pitch_and_rate(body.angular_velocity.available().unwrap());
        if f[2] == 0 {
            assert_eq!(r, Err(PitchError::NearSingularity));
        } else {
            assert_eq!(r, Ok((0, 45_000 * f[2].signum())));
        }
    }
}
#[test]
fn bounded_state_size_and_static_tracking() {
    assert!(core::mem::size_of::<AttitudeEstimator>() <= 512);
    for pitch in [-80_f64, -45., 0., 45., 80.] {
        let theta = pitch.to_radians();
        let force = [
            (-theta.sin() * 1e6).round() as i32,
            0,
            (theta.cos() * 1e6).round() as i32,
        ];
        let mut e = estimator(config(None));
        e.begin_initialization(assert_immobile());
        for t in (0..=200_000).step_by(5000) {
            e.initialize_sample(&sample(t, force, [0; 3]), Immobility::Maintained);
        }
        for t in (205_000..=10_200_000).step_by(5000) {
            accepted(&mut e, sample(t, force, [0; 3]), EstimatorState::Valid);
        }
        let snapshot = e.snapshot();
        assert!(snapshot.reference_ready);
        assert!(
            (f64::from(snapshot.pitch_and_rate.unwrap().unwrap().0) / 1000. - pitch).abs() <= 0.01
        );
    }
}

#[test]
fn short_drops_never_grant_time_and_clock_regression_is_detected() {
    let (mut e, t) = initialized(config(None));
    let before = e.snapshot();
    assert_eq!(
        e.update(&good(t + 800)),
        EstimatorUpdate::Dropped(DroppedSample::TooSoon)
    );
    assert_eq!(
        e.update(&good(t + 800)),
        EstimatorUpdate::Dropped(DroppedSample::Duplicate)
    );
    assert_eq!(before, e.snapshot());
    assert_eq!(
        e.update(&good(t + 700)),
        EstimatorUpdate::Fault(EstimatorFault::ClockRegression)
    );
    assert_retained(before, e.snapshot());
}

#[test]
fn norm_preserving_false_reference_rejected_and_small_bias_characterized() {
    let (mut e, t) = initialized(config(Some((0, 0))));
    let theta = 20_f64.to_radians();
    let false_force = [
        (theta.sin() * 1e6).round() as i32,
        0,
        (theta.cos() * 1e6).round() as i32,
    ];
    let initial = e.snapshot().up_q30;
    for dt in (5000..=300_000).step_by(5000) {
        accepted(
            &mut e,
            sample(t + dt, false_force, [0; 3]),
            EstimatorState::GyroOnly,
        );
        let snap = e.snapshot();
        assert_eq!(snap.raw_score_q16, 0);
        assert_eq!(snap.effective_score_q16, 0);
        assert_eq!(snap.up_q30, initial);
    }
    for dt in (305_000..355_000).step_by(5000) {
        accepted(&mut e, good(t + dt), EstimatorState::GyroOnly);
    }
    accepted(&mut e, good(t + 355_000), EstimatorState::Valid);
    assert_eq!(e.snapshot().effective_score_q16, 0);
    // Norm-preserving 2° false reference remains indistinguishable; a
    // valid score must not be interpreted as physical truth (P4).
    let (mut e, t) = initialized(config(None));
    let theta = 2_f64.to_radians();
    let force = [
        (theta.sin() * 1e6).round() as i32,
        0,
        (theta.cos() * 1e6).round() as i32,
    ];
    for dt in (5000..=1_000_000).step_by(5000) {
        accepted(&mut e, sample(t + dt, force, [0; 3]), EstimatorState::Valid);
    }
    let pitch = e.snapshot().pitch_and_rate.unwrap().unwrap().0;
    assert!(
        (-2000..=-1500).contains(&pitch),
        "false reference bias {pitch}"
    );
}

#[test]
fn noisy_pitch_motion_tracking_with_actual_jitter() {
    use std::f64::consts::PI;
    for initial_seed in [0_u64, 7, 42] {
        let (mut e, t) = initialized(config(None));
        let mut now = t;
        let mut seed = initial_seed;
        let mut sum = 0_f64;
        let mut peak = 0_f64;
        let mut count = 0_u32;
        // Start at zero pitch, smooth sinusoidal motion, actual timestamp
        // and right-end gyro sampling as specified by the predictor.
        while now - t < 10_000_000 {
            let mut rng = || {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                seed >> 32
            };
            now += 1500 + rng() % 2001;
            let s = (now - t) as f64 / 1e6;
            let theta = 10_f64.to_radians() * (2. * PI * s).sin();
            let rate = 10_000. * 2. * PI * (2. * PI * s).cos();
            let mut force = [
                (-theta.sin() * 1e6).round() as i32,
                0,
                (theta.cos() * 1e6).round() as i32,
            ];
            for v in &mut force {
                *v += (rng() % 4001) as i32 - 2000;
            }
            let rate = [
                (rng() % 101) as i32 - 50,
                rate.round() as i32 + (rng() % 101) as i32 - 50,
                (rng() % 101) as i32 - 50,
            ];
            accepted(&mut e, sample(now, force, rate), EstimatorState::Valid);
            let observed = f64::from(e.snapshot().pitch_and_rate.unwrap().unwrap().0) / 1000.;
            let err = (observed - theta.to_degrees()).abs();
            peak = peak.max(err);
            sum += err * err;
            count += 1;
        }
        let rms = (sum / f64::from(count)).sqrt();
        eprintln!("noisy pitch seed={initial_seed}, RMS={rms:.6} deg peak={peak:.6} deg");
        assert!(rms <= 0.4 && peak <= 1.);
    }
}

fn check_control_projection(e: &AttitudeEstimator, now: u64) {
    let c = e.control_estimate();
    let s = e.snapshot();
    assert_eq!(c.state, s.state);
    assert_eq!(c.fault, s.fault);
    assert_eq!(c.sample_time, s.sample_time);
    assert_eq!(c.up_q30, s.up_q30);
    assert_eq!(c.upright_hemisphere, s.upright_hemisphere);
    assert_eq!(c.pitch_and_rate, s.pitch_and_rate);
    assert_eq!(c.reference_ready, s.reference_ready);
    assert_eq!(c.gyro_only_budget_available, s.gyro_only_budget_available);
    for age in [0, 499, 5000, u64::MAX] {
        assert_eq!(
            c.is_fresh(SampleTime::from_us(now), age),
            s.is_fresh(SampleTime::from_us(now), age)
        );
    }
}

#[test]
fn lightweight_control_projection_matches_full_snapshot_all_states() {
    assert!(core::mem::size_of::<ControlEstimate>() <= 64);
    for bounds in [None, Some((0, 0)), Some((2000, 100_000))] {
        let mut e = estimator(config(bounds));
        check_control_projection(&e, 0);
        e.begin_initialization(assert_immobile());
        for t in (0..=200_000).step_by(5000) {
            e.initialize_sample(&good(t), Immobility::Maintained);
            check_control_projection(&e, t);
        }
        for t in (205_000..=400_000).step_by(5000) {
            e.update(&good(t));
            check_control_projection(&e, t);
        }
        // Episode, intermittent recovery, full ramp then another loss.
        for t in (405_000..=1_200_000).step_by(5000) {
            let s = if t < 500_000 || t == 535_000 || t >= 1_100_000 {
                bad(t)
            } else {
                good(t)
            };
            e.update(&s);
            check_control_projection(&e, t);
        }
        e.update(&good(0));
        check_control_projection(&e, 0);
        e.reset();
        check_control_projection(&e, 1_200_000);
    }
    for f in [[1_000_000, 0, 0], [0, 0, -1_000_000]] {
        let mut e = estimator(config(None));
        e.begin_initialization(assert_immobile());
        for t in (0..=200_000).step_by(5000) {
            e.initialize_sample(&sample(t, f, [0; 3]), Immobility::Maintained);
        }
        check_control_projection(&e, 200_000);
        if f[2] == 0 {
            assert_eq!(
                e.control_estimate().pitch_and_rate,
                Some(Err(PitchError::NearSingularity))
            );
        } else {
            assert_eq!(e.control_estimate().upright_hemisphere, Some(false));
        }
    }
}

#[test]
fn control_projection_retains_last_accepted_timestamp_after_drop() {
    // N17: observed time is not accepted time and cannot refresh control data.
    let (mut e, t) = initialized(config(None));
    let before = e.control_estimate();
    assert_eq!(
        e.update(&good(t + 999)),
        EstimatorUpdate::Dropped(DroppedSample::TooSoon)
    );
    let after = e.control_estimate();
    assert_eq!(after, before);
    assert_eq!(after.sample_time, Some(SampleTime::from_us(t)));
    assert!(after.is_fresh(SampleTime::from_us(t + 999), 999));
    assert!(!after.is_fresh(SampleTime::from_us(t + 999), 998));
    accepted(&mut e, good(t + 1000), EstimatorState::Valid);
    assert_eq!(
        e.control_estimate().sample_time,
        Some(SampleTime::from_us(t + 1000))
    );
}

#[test]
fn control_projection_invalid_is_never_fresh_even_with_retained_time() {
    // N20: fault retains diagnostic geometry/time but revokes freshness.
    let (mut e, t) = initialized(config(None));
    assert!(e.control_estimate().is_fresh(SampleTime::from_us(t), 0));
    let mut s = good(t + 1);
    s.angular_velocity = Measurement::Missing;
    assert_eq!(
        e.update(&s),
        EstimatorUpdate::Fault(EstimatorFault::GyroUnavailable(Unavailable::Missing))
    );
    let c = e.control_estimate();
    assert_eq!(c.state, EstimatorState::Invalid);
    assert_eq!(c.sample_time, Some(SampleTime::from_us(t)));
    assert!(c.up_q30.is_some());
    assert!(!c.is_fresh(SampleTime::from_us(t), 0));
    assert!(!c.is_fresh(SampleTime::from_us(t + 1), u64::MAX));
}

#[test]
fn control_projection_preserves_signed_nonzero_pitch_rate() {
    // N24: pure pitch, upright, y=0 and z>0; projected rate equals gyro Y.
    for rate in [-45_000, 45_000] {
        let (mut e, t) = initialized(config(None));
        accepted(
            &mut e,
            sample(t + 1000, [0, 0, 1_000_000], [0, rate, 0]),
            EstimatorState::Valid,
        );
        let c = e.control_estimate();
        let (pitch, projected_rate) = c.pitch_and_rate.unwrap().unwrap();
        assert_eq!(projected_rate, rate);
        assert_eq!(pitch.signum(), rate.signum());
        assert_eq!(c.pitch_and_rate, e.snapshot().pitch_and_rate);
    }
}
