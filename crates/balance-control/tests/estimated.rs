use attitude_estimator::*;
use balance_control::*;
use pid_core::Limits;

fn config() -> Config {
    Config {
        kp: Gain::new(1, 100),
        kd: Gain::new(1, 1000),
        max_steps_s: 400,
        max_abs_angle_mdeg: 20_000,
        max_sample_age_us: 3_000,
        min_interval_us: 2_000,
        max_interval_us: 3_000,
        motor_sign: 1,
    }
}
fn policy(allow: bool) -> EstimatePolicy {
    EstimatePolicy {
        max_abs_lateral_up_q30: 1 << 28,
        allow_qualified_gyro_only: allow,
    }
}
fn estimator_config(qualified: bool) -> EstimatorConfig {
    EstimatorConfig {
        qualified_gyro_bounds: qualified.then(|| QualifiedGyroBounds::new(0, 0).unwrap()),
        ..Default::default()
    }
}
fn build(allow: bool) -> EstimatedBalanceController {
    EstimatedBalanceController::new(
        config(),
        estimator_config(allow),
        Calibration::IDENTITY,
        Mounting::IDENTITY,
        policy(allow),
    )
    .unwrap()
}
fn authorization() -> ArmAuthorization {
    ArmAuthorization::caller_asserts_runtime_and_physical_qualification()
}
fn sample(t: u64, force: [i32; 3], gyro: [i32; 3]) -> InertialSample {
    InertialSample {
        sample_time: SampleTime::from_us(t),
        specific_force: Measurement::Available(SpecificForce::from_ug(force).unwrap()),
        angular_velocity: Measurement::Available(AngularVelocity::from_mdeg_s(gyro).unwrap()),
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
fn init(c: &mut EstimatedBalanceController, force: [i32; 3]) {
    assert!(
        c.begin_initialization(ImmobilizationAssertion::caller_asserts_physical_immobilization())
    );
    for t in (0..=200_000).step_by(5000) {
        let s = sample(t, force, [0; 3]);
        assert_eq!(
            c.initialize_sample(&s, Immobility::Maintained, t).unwrap(),
            if t == 200_000 {
                EstimatorUpdate::Accepted(EstimatorState::Valid)
            } else {
                EstimatorUpdate::Initializing
            }
        );
    }
}
fn ready(c: &mut EstimatedBalanceController, force: [i32; 3]) -> u64 {
    init(c, force);
    for t in (205_000..=400_000).step_by(5000) {
        let s = sample(t, force, [0; 3]);
        assert_eq!(
            c.update(&s, || t),
            Ok(EstimatedCycle::Observed(EstimatorUpdate::Accepted(
                EstimatorState::Valid
            )))
        );
    }
    assert!(c.control_estimate().reference_ready);
    400_000
}
fn armed(allow: bool) -> (EstimatedBalanceController, u64) {
    let mut c = build(allow);
    let t = ready(&mut c, [0, 0, 1_000_000]);
    c.arm(t, authorization()).unwrap();
    (c, t)
}
fn command(c: &mut EstimatedBalanceController, s: InertialSample) -> VelocityCommand {
    let t = s.sample_time.us();
    match c.update(&s, || t).unwrap() {
        EstimatedCycle::Command(v) => v,
        other => panic!("expected command, got {other:?}"),
    }
}

#[test]
fn incompatible_timing_and_envelope_refused() {
    for cfg in [
        Config {
            min_interval_us: 999,
            ..config()
        },
        Config {
            max_interval_us: 5001,
            max_sample_age_us: 6000,
            ..config()
        },
        Config {
            max_sample_age_us: 2999,
            ..config()
        },
        Config {
            max_sample_age_us: 10001,
            ..config()
        },
    ] {
        assert!(matches!(
            EstimatedBalanceController::new(
                cfg,
                estimator_config(false),
                Calibration::IDENTITY,
                Mounting::IDENTITY,
                policy(false)
            ),
            Err(EstimatedFault::IncompatibleTiming)
        ));
    }
    assert!(matches!(
        EstimatedBalanceController::new(
            config(),
            estimator_config(false),
            Calibration::IDENTITY,
            Mounting::IDENTITY,
            policy(true)
        ),
        Err(EstimatedFault::UnqualifiedContinuation)
    ));
    assert!(matches!(
        EstimatedBalanceController::new(
            config(),
            estimator_config(false),
            Calibration::IDENTITY,
            Mounting::IDENTITY,
            EstimatePolicy {
                max_abs_lateral_up_q30: 1 << 30,
                ..policy(false)
            }
        ),
        Err(EstimatedFault::InvalidEnvelope)
    ));
}

#[test]
fn explicit_arm_requires_readiness_and_freshness() {
    let mut c = build(false);
    assert_eq!(
        c.arm(0, authorization()),
        Err(EstimatedFault::EstimateNotReady)
    );
    init(&mut c, [0, 0, 1_000_000]);
    assert_eq!(
        c.arm(200_000, authorization()),
        Err(EstimatedFault::ReferenceNotReady)
    );
    for t in (205_000..=400_000).step_by(5000) {
        c.update(&good(t), || t).unwrap();
    }
    assert_eq!(
        c.arm(403_001, authorization()),
        Err(EstimatedFault::StaleEstimate)
    );
    assert!(!c.is_armed());
    c.update(&good(405_000), || 405_000).unwrap();
    c.arm(408_000, authorization()).unwrap(); // inclusive age boundary
    assert!(c.is_armed());
}

#[test]
fn geometry_and_pitch_gate_before_arm() {
    for (force, error) in [
        ([0, 0, -1_000_000], EstimatedFault::NotUpright),
        ([1_000_000, 0, 0], EstimatedFault::GeometryUnavailable),
        ([0, 600_000, 800_000], EstimatedFault::ExcessiveLateralTilt),
        (
            [600_000, 0, 800_000],
            EstimatedFault::Controller(Fault::ExcessiveTilt),
        ),
    ] {
        let mut c = build(false);
        let t = ready(&mut c, force);
        assert_eq!(c.arm(t, authorization()), Err(error));
        assert!(!c.is_armed());
    }
}

#[test]
fn pd_first_cycle_and_external_rate_match_legacy() {
    for motor_sign in [-1, 1] {
        let cfg = Config {
            motor_sign,
            ..config()
        };
        let mut c = EstimatedBalanceController::new(
            cfg,
            estimator_config(false),
            Calibration::IDENTITY,
            Mounting::IDENTITY,
            policy(false),
        )
        .unwrap();
        let t = ready(&mut c, [0, 0, 1_000_000]);
        c.arm(t, authorization()).unwrap();
        let mut old = BalanceController::new(cfg).unwrap();
        old.arm().unwrap();
        for (i, dt) in [2404, 4808, 7212, 9616].into_iter().enumerate() {
            let time = t + dt;
            let rate = if i % 2 == 0 { 30_000 } else { -45_000 };
            let output = command(&mut c, sample(time, [0, 0, 1_000_000], [0, rate, 0]));
            let (pitch, projected) = c.control_estimate().pitch_and_rate.unwrap().unwrap();
            assert_eq!(projected, rate);
            let expected = old
                .update(
                    Attitude {
                        angle_mdeg: pitch,
                        gyro_mdeg_s: rate,
                        sample_us: time,
                    },
                    time,
                )
                .unwrap();
            assert_eq!(output, expected);
            if i == 0 {
                assert_eq!(output, VelocityCommand::ZERO);
            } else {
                assert_ne!(output, VelocityCommand::ZERO);
            }
        }
    }
}

#[test]
fn stateful_pid_uses_external_rate_and_repeated_arm_does_not_reset() {
    let cfg = config();
    let mut c = EstimatedBalanceController::new_with_pid(
        cfg,
        estimator_config(true),
        Calibration::IDENTITY,
        Mounting::IDENTITY,
        policy(true),
        Gain::new(1, 1),
        Limits::new(-100, 100),
    )
    .unwrap();
    let t = ready(&mut c, [0, 0, 1_000_000]);
    c.arm(t, authorization()).unwrap();
    assert_eq!(command(&mut c, good(t + 2400)), VelocityCommand::ZERO);
    let mut s = bad(t + 4800);
    s.angular_velocity =
        Measurement::Available(AngularVelocity::from_mdeg_s([0, 45_000, 0]).unwrap());
    command(&mut c, s);
    let snap = *c.pid_snapshot().unwrap();
    assert_eq!(snap.d, 45);
    assert_ne!(snap.integral_numerator, 0);
    c.arm(t + 4800, authorization()).unwrap();
    assert_eq!(c.pid_snapshot(), Some(&snap));
    c.disarm();
    assert_eq!(c.pid_snapshot(), None);
    assert_eq!(
        c.arm(t + 4800, authorization()),
        Err(EstimatedFault::GyroOnlyNotAllowed)
    );
}

#[test]
fn gyro_only_disabled_and_no_new_arm_even_with_bounds() {
    let (mut c, t) = armed(false);
    assert_eq!(
        c.update(&bad(t + 2400), || t + 2400),
        Err(EstimatedFault::GyroOnlyNotAllowed)
    );
    assert!(!c.is_armed());
    assert_eq!(c.fault(), Some(EstimatedFault::GyroOnlyNotAllowed));
    c.disarm();
    assert_eq!(
        c.arm(t + 2400, authorization()),
        Err(EstimatedFault::GyroOnlyNotAllowed)
    );
    c.reset();
    assert_eq!(
        c.arm(t + 2400, authorization()),
        Err(EstimatedFault::EstimateNotReady)
    );
}

#[test]
fn qualified_episode_continues_until_exact_deadline_even_without_sample() {
    let (mut c, t) = armed(true);
    for dt in (2500..500_000).step_by(2500) {
        command(&mut c, bad(t + dt));
        assert_eq!(c.control_estimate().state, EstimatorState::GyroOnly);
    }
    assert_eq!(c.watchdog(t + 499_999), Ok(()));
    assert_eq!(
        c.watchdog(t + 500_000),
        Err(EstimatedFault::Estimator(EstimatorFault::GyroOnlyTimeout))
    );
    assert!(!c.is_armed());
    assert_eq!(
        c.update(&good(t + 500_000), || t + 500_000),
        Err(EstimatedFault::Estimator(EstimatorFault::GyroOnlyTimeout))
    );
}

#[test]
fn isolated_good_sample_does_not_extend_episode() {
    let (mut c, t) = armed(true);
    for dt in (2500..500_000).step_by(2500) {
        command(
            &mut c,
            if dt == 250_000 {
                good(t + dt)
            } else {
                bad(t + dt)
            },
        );
    }
    c.arm(t + 497_500, authorization()).unwrap();
    assert_eq!(
        c.update(&bad(t + 500_000), || t + 500_000),
        Err(EstimatedFault::Estimator(EstimatorFault::GyroOnlyTimeout))
    );
}

#[test]
fn confirmed_recovery_continues_without_reset_but_not_early_rearm() {
    let (mut c, t) = armed(true);
    for dt in (2500..=100_000).step_by(2500) {
        command(&mut c, bad(t + dt));
    }
    for dt in (102_500..=160_000).step_by(2500) {
        command(&mut c, good(t + dt));
    }
    assert_eq!(c.control_estimate().state, EstimatorState::Valid);
    assert!(!c.control_estimate().reference_ready);
    c.disarm();
    assert_eq!(
        c.arm(t + 160_000, authorization()),
        Err(EstimatedFault::ReferenceNotReady)
    );
    for dt in (162_500..=900_000).step_by(2500) {
        c.update(&good(t + dt), || t + dt).unwrap();
    }
    assert!(c.control_estimate().reference_ready);
    c.arm(t + 900_000, authorization()).unwrap();
    command(&mut c, bad(t + 902_500));
}

#[test]
fn duplicate_and_short_drop_do_not_advance_command_or_watchdog() {
    let (mut c, t) = armed(true);
    command(&mut c, good(t + 2400));
    let anchor = t + 2400;
    assert_eq!(
        c.update(&good(anchor), || anchor),
        Ok(EstimatedCycle::Dropped(DroppedSample::Duplicate))
    );
    assert_eq!(
        c.update(&good(anchor + 999), || anchor + 999),
        Ok(EstimatedCycle::Dropped(DroppedSample::TooSoon))
    );
    assert_eq!(
        c.control_estimate().sample_time,
        Some(SampleTime::from_us(anchor))
    );
    assert_eq!(c.watchdog(anchor + 3000), Ok(()));
    assert_eq!(
        c.watchdog(anchor + 3001),
        Err(EstimatedFault::StaleEstimate)
    );
    assert_eq!(
        c.update(&good(anchor + 4000), || anchor + 4000),
        Err(EstimatedFault::StaleEstimate)
    );
}

#[test]
fn strict_pid_interval_applies_even_first_sample() {
    let (mut c, t) = armed(true);
    assert_eq!(
        c.update(&good(t + 1500), || t + 1500),
        Err(EstimatedFault::Controller(Fault::BadSampleInterval))
    );
    assert!(!c.is_armed());
}

#[test]
fn late_sample_cannot_hide_expired_watchdog() {
    let (mut c, t) = armed(true);
    command(&mut c, good(t + 2400));
    assert_eq!(
        c.update(&good(t + 5500), || t + 5500),
        Err(EstimatedFault::StaleEstimate)
    );
    assert_eq!(
        c.control_estimate().sample_time,
        Some(SampleTime::from_us(t + 2400))
    );
}

#[test]
fn gyro_fault_at_new_short_timestamp_is_fatal() {
    let (mut c, t) = armed(true);
    let mut s = good(t + 1);
    s.angular_velocity = Measurement::Missing;
    assert_eq!(
        c.update(&s, || t + 1),
        Err(EstimatedFault::Estimator(EstimatorFault::GyroUnavailable(
            Unavailable::Missing
        )))
    );
    assert!(!c.is_armed());
}

#[test]
fn estimator_deadline_inclusive_and_late_projection_suppressed() {
    let (mut c, t) = armed(true);
    let s = good(t + 2400);
    // At exactly 250 us both deadlines now coincide.
    let mut times = [t + 2400, t + 2650, t + 2650].into_iter();
    assert_eq!(
        c.update(&s, || times.next().unwrap()),
        Ok(EstimatedCycle::Command(VelocityCommand::ZERO))
    );
    let s = good(t + 4800);
    let mut times = [t + 4800, t + 5051].into_iter();
    assert_eq!(
        c.update(&s, || times.next().unwrap()),
        Err(EstimatedFault::EstimatorDeadline)
    );
    assert!(!c.is_armed());
    assert_eq!(c.pid_snapshot(), None);
}

#[test]
fn deadline_on_dropped_sample_is_not_ignored() {
    let (mut c, t) = armed(true);
    let mut times = [t + 1, t + 252].into_iter();
    assert_eq!(
        c.update(&good(t + 1), || times.next().unwrap()),
        Err(EstimatedFault::EstimatorDeadline)
    );
}

#[test]
fn time_checks_before_and_after_pid() {
    let (mut c, t) = armed(true);
    let mut times = [t + 2400, t + 2450, t + 3001].into_iter();
    assert_eq!(
        c.update(&good(t + 2400), || times.next().unwrap()),
        Err(EstimatedFault::StaleEstimate)
    );
    let (mut c, t) = armed(true);
    let mut times = [t + 2400, t + 2399].into_iter();
    assert_eq!(
        c.update(&good(t + 2400), || times.next().unwrap()),
        Err(EstimatedFault::ClockRegression)
    );
    let (mut c, t) = armed(true);
    assert_eq!(
        c.update(&good(t + 2400), || t + 2399),
        Err(EstimatedFault::ClockRegression)
    );
}

#[test]
fn exceptional_gap_only_with_both_contracts_and_fresh_watchdog() {
    let cfg = Config {
        max_interval_us: 6000,
        max_sample_age_us: 6500,
        ..config()
    };
    let mut c = EstimatedBalanceController::new(
        cfg,
        estimator_config(true),
        Calibration::IDENTITY,
        Mounting::IDENTITY,
        policy(true),
    )
    .unwrap();
    let t = ready(&mut c, [0, 0, 1_000_000]);
    c.arm(t, authorization()).unwrap();
    command(&mut c, good(t + 6000));
    assert_eq!(c.control_estimate().state, EstimatorState::GyroOnly);
    assert_eq!(
        c.snapshot().reference,
        Some(ReferenceStatus::ExceptionalInterval)
    );
}

#[test]
fn calibration_change_latches_and_requires_fresh_initialization() {
    let (mut c, t) = armed(true);
    c.replace_calibration(Calibration::IDENTITY);
    assert!(!c.is_armed());
    assert_eq!(
        c.arm(t, authorization()),
        Err(EstimatedFault::Estimator(
            EstimatorFault::CalibrationChanged
        ))
    );
    c.reset();
    assert_eq!(
        c.arm(0, authorization()),
        Err(EstimatedFault::EstimateNotReady)
    );
    assert!(
        c.begin_initialization(ImmobilizationAssertion::caller_asserts_physical_immobilization())
    );
}

#[test]
fn gyro_only_error_budget_precedes_time_limit() {
    let est = EstimatorConfig {
        qualified_gyro_bounds: Some(QualifiedGyroBounds::new(2000, 0).unwrap()),
        ..Default::default()
    };
    let mut c = EstimatedBalanceController::new(
        config(),
        est,
        Calibration::IDENTITY,
        Mounting::IDENTITY,
        policy(true),
    )
    .unwrap();
    let t = ready(&mut c, [0, 0, 1_000_000]);
    c.arm(t, authorization()).unwrap();
    // At 2 ms: 4000 udeg residual error + 1000 udeg numeric allocation.
    // 219 steps are allowed, step 220 reaches exactly 1.1 degrees.
    for dt in (2000..440_000).step_by(2000) {
        command(&mut c, bad(t + dt));
    }
    assert_eq!(c.snapshot().gyro_only_error_udeg, Some(1_095_000));
    assert_eq!(
        c.update(&bad(t + 440_000), || t + 440_000),
        Err(EstimatedFault::Estimator(
            EstimatorFault::GyroOnlyErrorBudget
        ))
    );
    assert!(!c.is_armed());
}

#[test]
fn live_pitch_and_lateral_limits_gate_gyro_only() {
    for (rate, expected) in [
        ([1_000_000, 0, 0], EstimatedFault::ExcessiveLateralTilt),
        ([-1_000_000, 0, 0], EstimatedFault::ExcessiveLateralTilt),
        (
            [0, 1_000_000, 0],
            EstimatedFault::Controller(Fault::ExcessiveTilt),
        ),
        (
            [0, -1_000_000, 0],
            EstimatedFault::Controller(Fault::ExcessiveTilt),
        ),
    ] {
        let (mut c, t) = armed(true);
        let mut fault = None;
        for dt in (2400..=48_000).step_by(2400) {
            let mut s = bad(t + dt);
            s.angular_velocity =
                Measurement::Available(AngularVelocity::from_mdeg_s(rate).unwrap());
            match c.update(&s, || t + dt) {
                Ok(EstimatedCycle::Command(_)) => (),
                Err(e) => {
                    fault = Some(e);
                    break;
                }
                other => panic!("unexpected {other:?}"),
            }
        }
        assert_eq!(fault, Some(expected));
        assert!(!c.is_armed());
    }
}

#[test]
fn coupled_motion_with_qualified_imu_point_hint_and_unqualified_fallback() {
    use std::f64::consts::PI;
    // Prescribed physical cart/pendulum trajectory, not a closed-loop
    // stability claim. Independent rigid-body acceleration at IMU point.
    for amplitude in [-8_f64, 8.] {
        let a = amplitude.to_radians();
        let initial_force = [
            (-a.sin() * 1e6).round() as i32,
            0,
            (a.cos() * 1e6).round() as i32,
        ];
        for variant in [0, 1, 2] {
            let hint_policy = if variant == 0 {
                HintPolicy::Disabled
            } else {
                HintPolicy::QualifiedIndependent
            };
            let est = EstimatorConfig {
                fusion: FusionConfig::new(500_000, hint_policy).unwrap(),
                ..estimator_config(true)
            };
            let mut c = EstimatedBalanceController::new(
                config(),
                est,
                Calibration::IDENTITY,
                Mounting::IDENTITY,
                policy(true),
            )
            .unwrap();
            let origin = ready(&mut c, initial_force);
            c.arm(origin, authorization()).unwrap();
            let mut peak = 0_f64;
            let mut sum = 0.;
            let mut count = 0;
            let mut fault = None;
            let w = 2. * PI * 0.7;
            for i in 1..=4160_u64 {
                let t = origin + i * 2404;
                let seconds = (t - origin) as f64 / 1e6;
                let theta = a * (w * seconds).cos();
                let rate = -a * w * (w * seconds).sin();
                let dd = -w * w * theta;
                let (l, h, g) = (0.25, 0.10, 9.80665);
                let xdd = (g * theta.sin() - l * dd) / theta.cos();
                let ax = xdd + h * theta.cos() * dd - h * theta.sin() * rate * rate;
                let az = -h * theta.sin() * dd - h * theta.cos() * rate * rate;
                let hint = [
                    (ax * theta.cos() - az * theta.sin()) / g,
                    0.,
                    (ax * theta.sin() + az * theta.cos()) / g,
                ];
                let force = [
                    (hint[0] - theta.sin()) * 1e6,
                    0.,
                    (hint[2] + theta.cos()) * 1e6,
                ]
                .map(|v| v.round() as i32);
                let mut s = sample(t, force, [0, (rate.to_degrees() * 1000.).round() as i32, 0]);
                s.acceleration_aid = AccelerationAid::Available(
                    AccelerationHint::new(
                        hint.map(|v| (v * 1e6).round() as i32),
                        s.sample_time,
                        if variant == 2 {
                            AccelerationSource::CommandModel
                        } else {
                            AccelerationSource::IndependentlyObserved
                        },
                        2, // conservative bound includes synthetic quantization
                    )
                    .unwrap(),
                );
                match c.update(&s, || t) {
                    Ok(EstimatedCycle::Command(_)) => {
                        let error =
                            (f64::from(c.control_estimate().pitch_and_rate.unwrap().unwrap().0)
                                / 1000.
                                - theta.to_degrees())
                            .abs();
                        peak = peak.max(error);
                        sum += error * error;
                        count += 1;
                        if variant == 1 {
                            assert_eq!(c.control_estimate().state, EstimatorState::Valid);
                        } else {
                            assert!(matches!(
                                c.snapshot().hint_status,
                                Some(HintStatus::Rejected(_, HintRejection::SourceNotEnabled))
                            ));
                        }
                    }
                    Err(e) => {
                        fault = Some(e);
                        break;
                    }
                    other => panic!("unexpected {other:?}"),
                }
            }
            let rms = (sum / f64::from(count)).sqrt();
            eprintln!("D3 integration amplitude={amplitude} variant={variant} count={count} rms={rms:.4} peak={peak:.4} fault={fault:?}");
            if variant == 1 {
                assert_eq!(count, 4160);
                assert!(rms <= 0.4 && peak <= 1.);
                assert_eq!(fault, None);
            } else {
                // Source rejection is not physical validation or universal
                // detection. This particular large-amplitude trace expires.
                assert_eq!(
                    fault,
                    Some(EstimatedFault::Estimator(EstimatorFault::GyroOnlyTimeout))
                );
            }
        }
    }
}

#[test]
fn repeated_arm_cannot_refresh_watchdog_timestamp() {
    let (mut c, t) = armed(true);
    command(&mut c, good(t + 2400));
    c.arm(t + 4400, authorization()).unwrap();
    assert_eq!(c.watchdog(t + 5400), Ok(()));
    assert_eq!(c.watchdog(t + 5401), Err(EstimatedFault::StaleEstimate));
    assert!(!c.is_armed());
}

#[test]
fn arming_watchdog_uses_accepted_sample_time_not_request_time() {
    // M20: at arm the current sample is already 100 us old.
    let mut c = build(true);
    let t = ready(&mut c, [0, 0, 1_000_000]);
    c.arm(t + 100, authorization()).unwrap();
    assert_eq!(c.watchdog(t + 3000), Ok(()));
    assert_eq!(c.watchdog(t + 3001), Err(EstimatedFault::StaleEstimate));
    assert!(!c.is_armed());
}

#[test]
fn sample_future_at_entry_is_rejected_even_if_processing_clock_catches_up() {
    // M24: a later clock reading cannot retroactively validate input.
    let (mut c, t) = armed(true);
    let sample = good(t + 2400);
    let mut readings = [t + 2399, t + 2400, t + 2401].into_iter();
    assert_eq!(
        c.update(&sample, || readings.next().unwrap()),
        Err(EstimatedFault::ClockRegression)
    );
    assert_eq!(readings.next(), Some(t + 2400));
    assert_eq!(
        c.control_estimate().sample_time,
        Some(SampleTime::from_us(t))
    );
    assert!(!c.is_armed());
}

#[test]
fn subsequent_calibration_fault_cannot_overwrite_first_fault() {
    // M25: calibration replacement invokes fail() even after a fault.
    let (mut c, t) = armed(true);
    assert_eq!(c.watchdog(t + 3001), Err(EstimatedFault::StaleEstimate));
    c.replace_calibration(Calibration::IDENTITY);
    assert_eq!(c.fault(), Some(EstimatedFault::StaleEstimate));
    assert_eq!(
        c.arm(t + 3001, authorization()),
        Err(EstimatedFault::StaleEstimate)
    );
    c.disarm();
    assert_eq!(c.fault(), Some(EstimatedFault::StaleEstimate));
    c.reset();
    assert_eq!(c.fault(), None);
    assert_eq!(
        c.arm(0, authorization()),
        Err(EstimatedFault::EstimateNotReady)
    );
}

#[test]
fn complete_cycle_deadline_at_249_250_251_for_pd_and_pid() {
    assert_eq!(CONTROL_BUDGET_US, 250);
    assert_eq!(ESTIMATOR_BUDGET_US, 250);
    for pid in [false, true] {
        for elapsed in [249, 250, 251] {
            let mut c = if pid {
                EstimatedBalanceController::new_with_pid(
                    config(),
                    estimator_config(true),
                    Calibration::IDENTITY,
                    Mounting::IDENTITY,
                    policy(true),
                    Gain::new(1, 1),
                    Limits::new(-100, 100),
                )
                .unwrap()
            } else {
                build(true)
            };
            let t = ready(&mut c, [0, 0, 1_000_000]);
            c.arm(t, authorization()).unwrap();
            assert_eq!(command(&mut c, good(t + 2400)), VelocityCommand::ZERO);
            let start = t + 4800;
            let sample = sample(start, [0, 0, 1_000_000], [0, 45_000, 0]);
            let mut readings = [start, start + 100, start + elapsed].into_iter();
            let result = c.update(&sample, || readings.next().unwrap());
            if elapsed <= 250 {
                assert!(
                    matches!(result, Ok(EstimatedCycle::Command(v)) if v != VelocityCommand::ZERO)
                );
                assert!(c.is_armed());
                assert_eq!(c.pid_snapshot().is_some(), pid);
            } else {
                assert_eq!(result, Err(EstimatedFault::ControlDeadline));
                assert!(!c.is_armed());
                assert_eq!(c.pid_snapshot(), None);
                assert_eq!(c.fault(), Some(EstimatedFault::ControlDeadline));
                c.disarm();
                assert_eq!(
                    c.arm(start + elapsed, authorization()),
                    Err(EstimatedFault::ControlDeadline)
                );
            }
        }
    }
}

#[test]
fn first_zero_command_cannot_bypass_complete_cycle_deadline() {
    let (mut c, t) = armed(true);
    let start = t + 2400;
    let mut readings = [start, start + 100, start + 251].into_iter();
    assert_eq!(
        c.update(&good(start), || readings.next().unwrap()),
        Err(EstimatedFault::ControlDeadline)
    );
    assert!(!c.is_armed());
}
