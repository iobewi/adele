use balance_control::{Attitude, BalanceController, Config, Fault, Gain, VelocityCommand};
use pid_core::Limits;

fn config() -> Config {
    Config {
        kp: Gain::new(1, 100),
        kd: Gain::new(1, 1000),
        max_steps_s: 400,
        max_abs_angle_mdeg: 20_000,
        max_sample_age_us: 3000,
        min_interval_us: 2000,
        max_interval_us: 3000,
        motor_sign: 1,
    }
}

fn sample(angle_mdeg: i32, gyro_mdeg_s: i32, sample_us: u64) -> Attitude {
    Attitude {
        angle_mdeg,
        gyro_mdeg_s,
        sample_us,
    }
}

#[test]
fn explicit_zero_ki_matches_original_for_both_polarities() {
    for motor_sign in [-1, 1] {
        for (kp, kd) in [
            (Gain::new(0, 1), Gain::new(0, 1)),
            (Gain::new(1, 100), Gain::new(1, 1000)),
            (Gain::new(3, 7), Gain::new(11, 13)),
            (Gain::new(i32::MAX, 1), Gain::new(i32::MAX, 1)),
        ] {
            let config = Config {
                motor_sign,
                kp,
                kd,
                ..config()
            };
            let mut legacy = BalanceController::new(config).unwrap();
            let mut stateful =
                BalanceController::new_with_pid(config, Gain::new(0, 1), Limits::new(0, 0))
                    .unwrap();
            legacy.arm().unwrap();
            stateful.arm().unwrap();
            let origin = sample(100, 0, 1000);
            assert_eq!(legacy.update(origin, 1000), Ok(VelocityCommand::ZERO));
            assert_eq!(stateful.update(origin, 1000), Ok(VelocityCommand::ZERO));
            assert_eq!(stateful.pid_snapshot(), None);
            let mut time = 1000;
            for angle in [-20_000, -999, -1, 0, 1, 999, 20_000] {
                for rate in [i32::MIN, -1001, -1, 0, 1, 1001, i32::MAX] {
                    time += 2404;
                    let measurement = sample(angle, rate, time);
                    assert_eq!(
                        legacy.update(measurement, time),
                        stateful.update(measurement, time)
                    );
                    let p =
                        i128::from(kp.numerator) * i128::from(angle) / i128::from(kp.denominator);
                    let d =
                        i128::from(kd.numerator) * i128::from(rate) / i128::from(kd.denominator);
                    let snap = stateful.pid_snapshot().unwrap();
                    assert_eq!(snap.unsaturated, p + d);
                    assert_eq!(snap.i, 0);
                }
            }
        }
    }
}

#[test]
fn integrator_resets_at_lifecycle_boundaries_but_repeated_arm_is_idempotent() {
    let mut c =
        BalanceController::new_with_pid(config(), Gain::new(1, 1), Limits::new(-100, 100)).unwrap();
    c.arm().unwrap();
    assert_eq!(
        c.update(sample(1000, 0, 1000), 1000),
        Ok(VelocityCommand::ZERO)
    );
    assert_eq!(c.pid_snapshot(), None);
    assert_eq!(
        c.update(sample(1000, 0, 3400), 3400).unwrap().left_steps_s,
        -12
    );
    let previous = *c.pid_snapshot().unwrap();
    assert_eq!(previous.integral_numerator, 2_400_000);
    c.arm().unwrap();
    assert_eq!(c.pid_snapshot(), Some(&previous));
    assert_eq!(
        c.update(sample(1000, 0, 5800), 5800).unwrap().left_steps_s,
        -14
    );
    assert_eq!(
        c.update(sample(1000, 0, 5800), 5800),
        Err(Fault::BadSampleInterval)
    );
    assert_eq!(c.pid_snapshot(), None);
    assert_eq!(c.arm(), Err(Fault::BadSampleInterval));
    c.disarm();
    c.arm().unwrap();
    assert_eq!(
        c.update(sample(1000, 0, 9000), 9000),
        Ok(VelocityCommand::ZERO)
    );
    assert_eq!(
        c.update(sample(1000, 0, 11_400), 11_400)
            .unwrap()
            .left_steps_s,
        -12
    );
    c.disarm();
    assert_eq!(c.pid_snapshot(), None);
    assert_eq!(
        c.update(sample(1000, 0, 14_000), 14_000),
        Err(Fault::NotArmed)
    );
}

#[test]
fn fault_contract_preserved_in_explicit_pid_mode() {
    for (attitude, now, expected) in [
        (sample(0, 0, 999), 3400, Fault::TimeRegression),
        (sample(0, 0, 3400), 6401, Fault::StaleSample),
        (sample(20_001, 0, 3400), 3400, Fault::ExcessiveTilt),
        (sample(0, 0, 1100), 3400, Fault::BadSampleInterval),
        (sample(0, 0, 5000), 5000, Fault::BadSampleInterval),
    ] {
        let mut c =
            BalanceController::new_with_pid(config(), Gain::new(1, 1), Limits::new(-100, 100))
                .unwrap();
        c.arm().unwrap();
        c.update(sample(0, 0, 1000), 1000).unwrap();
        c.arm().unwrap();
        assert_eq!(c.update(attitude, now), Err(expected));
        assert_eq!(c.fault(), Some(expected));
        assert!(!c.is_armed());
        assert_eq!(c.pid_snapshot(), None);
    }
}

#[test]
fn new_mode_validates_integral_and_time_domain_without_narrowing_legacy() {
    assert!(matches!(
        BalanceController::new_with_pid(config(), Gain::new(1, 0), Limits::new(-100, 100)),
        Err(Fault::InvalidConfig)
    ));
    assert!(matches!(
        BalanceController::new_with_pid(config(), Gain::new(1, 1), Limits::new(1, 100)),
        Err(Fault::InvalidConfig)
    ));
    let wide = Config {
        max_interval_us: u64::from(u32::MAX) + 1,
        ..config()
    };
    assert!(BalanceController::new(wide).is_ok());
    assert!(matches!(
        BalanceController::new_with_pid(wide, Gain::new(1, 1), Limits::new(-100, 100)),
        Err(Fault::InvalidConfig)
    ));
}
