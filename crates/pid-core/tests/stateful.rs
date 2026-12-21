use pid_core::{Derivative, Gain, Gains, Limits, Pd, Pid, PidConfig, PidError, Sample};

const ZERO: Gain = Gain::new(0, 1);
const ONE: Gain = Gain::new(1, 1);

fn config(kp: Gain, ki: Gain, kd: Gain) -> PidConfig {
    PidConfig {
        gains: Gains { kp, ki, kd },
        output_limits: Limits::new(i32::MIN, i32::MAX),
        integral_limits: Limits::new(i32::MIN, i32::MAX),
        min_dt_us: 1,
        max_dt_us: u32::MAX,
    }
}

fn external(error: i32, rate: i32, elapsed_us: u32) -> Sample {
    Sample {
        error,
        elapsed_us,
        derivative: Derivative::External(rate),
    }
}

#[test]
fn all_modes_and_zero_control() {
    for (kp, ki, kd, expected) in [
        (Gain::new(2, 1), ZERO, ZERO, (8, 0, 0, 8)),
        (Gain::new(2, 1), Gain::new(3, 1), ZERO, (8, 6, 0, 14)),
        (Gain::new(2, 1), ZERO, ONE, (8, 0, 6, 14)),
        (Gain::new(2, 1), Gain::new(3, 1), ONE, (8, 6, 6, 20)),
        (ZERO, ZERO, ZERO, (0, 0, 0, 0)),
    ] {
        let cfg = config(kp, ki, kd);
        let mut pid = Pid::new(cfg).unwrap();
        assert_eq!(pid.config(), cfg);
        let result = pid.step(external(4, 6, 500_000)).unwrap();
        assert_eq!((result.p, result.i, result.d, result.output), expected);
        assert_eq!(pid.last_snapshot(), Some(&result));
    }
}

#[test]
fn validates_each_configuration_field() {
    let valid = config(ONE, ONE, ONE);
    for invalid in [Gain::new(-1, 1), Gain::new(1, 0), Gain::new(0, -1)] {
        for gains in [
            Gains {
                kp: invalid,
                ..valid.gains
            },
            Gains {
                ki: invalid,
                ..valid.gains
            },
            Gains {
                kd: invalid,
                ..valid.gains
            },
        ] {
            assert_eq!(
                Pid::new(PidConfig { gains, ..valid }),
                Err(PidError::InvalidGain)
            );
        }
    }
    for (output_limits, integral_limits, min_dt_us, max_dt_us, error) in [
        (
            Limits::new(1, -1),
            valid.integral_limits,
            1,
            1,
            PidError::InvalidOutputLimits,
        ),
        (
            valid.output_limits,
            Limits::new(1, 2),
            1,
            1,
            PidError::InvalidIntegralLimits,
        ),
        (
            valid.output_limits,
            Limits::new(-2, -1),
            1,
            1,
            PidError::InvalidIntegralLimits,
        ),
        (
            valid.output_limits,
            Limits::new(1, -1),
            1,
            1,
            PidError::InvalidIntegralLimits,
        ),
        (
            valid.output_limits,
            valid.integral_limits,
            0,
            1,
            PidError::InvalidIntervalLimits,
        ),
        (
            valid.output_limits,
            valid.integral_limits,
            2,
            1,
            PidError::InvalidIntervalLimits,
        ),
    ] {
        assert_eq!(
            Pid::new(PidConfig {
                output_limits,
                integral_limits,
                min_dt_us,
                max_dt_us,
                ..valid
            }),
            Err(error)
        );
    }
    assert!(Pid::new(PidConfig {
        output_limits: Limits::new(2, 2),
        integral_limits: Limits::new(0, 0),
        min_dt_us: 1,
        max_dt_us: 1,
        ..valid
    })
    .is_ok());
}

#[test]
fn rejects_inputs_without_changing_state_and_resets() {
    let mut pid = Pid::new(PidConfig {
        output_limits: Limits::new(-40, 100),
        min_dt_us: 10,
        max_dt_us: 100,
        ..config(ONE, ONE, ONE)
    })
    .unwrap();
    assert_eq!(pid.last_snapshot(), None);
    assert_eq!(pid.step(external(5, 0, 0)), Err(PidError::InvalidInterval));
    pid.step(external(5, 1, 20)).unwrap();
    let before = pid.clone();
    for dt in [0, 9, 101, u32::MAX] {
        assert_eq!(pid.step(external(3, 0, dt)), Err(PidError::InvalidInterval));
        assert_eq!(pid, before);
    }
    for limits in [
        Limits::new(-41, 100),
        Limits::new(-40, 101),
        Limits::new(1, 0),
    ] {
        assert_eq!(
            pid.step_with_limits(external(3, 0, 20), limits),
            Err(PidError::InvalidEffectiveLimits)
        );
        assert_eq!(pid, before);
    }
    pid.reset();
    assert_eq!(pid.last_snapshot(), None);
    let next = pid
        .step(Sample {
            error: 15,
            elapsed_us: 10,
            derivative: Derivative::Calculated,
        })
        .unwrap();
    assert_eq!(next.d, 0);
    assert_eq!(next.integral_numerator, 150);
}

#[test]
fn pd_wide_oracle_and_legacy_equivalence() {
    let gains = [ZERO, ONE, Gain::new(3, 7), Gain::new(i32::MAX, 1)];
    let values = [i32::MIN, -9, -1, 0, 1, 9, i32::MAX];
    for kp in gains {
        for kd in gains {
            let legacy = Pd::new(kp, kd).unwrap();
            let mut pid = Pid::new(config(kp, ZERO, kd)).unwrap();
            for error in values {
                for rate in values {
                    let p =
                        i128::from(kp.numerator) * i128::from(error) / i128::from(kp.denominator);
                    let d =
                        i128::from(kd.numerator) * i128::from(rate) / i128::from(kd.denominator);
                    let expected = p + d;
                    let actual = pid.step(external(error, rate, 2404)).unwrap();
                    assert_eq!(i128::from(actual.p), p);
                    assert_eq!(actual.d, d);
                    assert_eq!(actual.unsaturated, expected);
                    assert_eq!(
                        actual.unsaturated,
                        i128::from(legacy.evaluate(error, rate).unwrap())
                    );
                    assert_eq!(actual.i, 0);
                    assert_eq!(actual.integral_numerator, 0);
                    assert_eq!(
                        i128::from(actual.output),
                        expected.clamp(i128::from(i32::MIN), i128::from(i32::MAX))
                    );
                }
            }
        }
    }
}

#[test]
fn retains_integral_fractions_and_cancels_both_signs() {
    let mut pid = Pid::new(config(ZERO, Gain::new(1, 3), ZERO)).unwrap();
    for sign in [1, -1] {
        pid.reset();
        for n in 1..=3000 {
            let result = pid.step(external(sign, 0, 1000)).unwrap();
            assert_eq!(result.integral_numerator, i128::from(sign * n) * 1000);
            assert_eq!(result.i, sign * (n / 3000));
        }
        let result = pid.step(external(-sign, 0, 3_000_000)).unwrap();
        assert_eq!(result.integral_numerator, 0);
        assert_eq!(result.i, 0);
    }
}

#[test]
fn extreme_integral_candidates_clamp_without_overflow() {
    let gain = Gain::new(i32::MAX, i32::MAX);
    for error in [i32::MIN, i32::MAX] {
        let mut pid = Pid::new(config(ZERO, gain, ZERO)).unwrap();
        let denominator = i128::from(i32::MAX) * 1_000_000;
        let expected = i128::from(error) * denominator;
        let result = pid.step(external(error, 0, u32::MAX)).unwrap();
        assert_eq!(result.integral_denominator, denominator);
        assert_eq!(result.integral_numerator, expected);
        assert_eq!(result.i, error);
        assert!(result.integral_clamped);
        let other = if error < 0 { i32::MAX } else { i32::MIN };
        let result = pid.step(external(other, 0, u32::MAX)).unwrap();
        assert_eq!(result.i, other);
    }
}

#[test]
fn computed_derivative_preserves_full_width_and_single_rounding() {
    let kd = Gain::new(i32::MAX, 7);
    let mut pid = Pid::new(config(ZERO, ZERO, kd)).unwrap();
    pid.step(external(i32::MIN, 0, 100)).unwrap();
    let sample = Sample {
        error: i32::MAX,
        elapsed_us: 1,
        derivative: Derivative::Calculated,
    };
    let result = pid.step(sample).unwrap();
    let expected =
        i128::from(i32::MAX) * (i128::from(i32::MAX) - i128::from(i32::MIN)) * 1_000_000 / 7;
    assert_eq!(result.d, expected);
    assert_eq!(result.output, i32::MAX);
    assert!(result.saturated);
    assert_eq!(pid.step(sample).unwrap().d, 0);
}

#[test]
fn integral_partial_crossing_and_effective_limit_tightening() {
    let mut pid = Pid::new(PidConfig {
        output_limits: Limits::new(-20, 10),
        integral_limits: Limits::new(-100, 100),
        ..config(ZERO, ONE, ZERO)
    })
    .unwrap();
    let crossing = pid.step(external(20, 0, 1_000_000)).unwrap();
    assert_eq!(crossing.i, 10);
    assert_eq!(crossing.output, 10);
    assert!(crossing.anti_windup_active);
    let held = pid
        .step_with_limits(external(5, 0, 1_000_000), Limits::new(-5, 5))
        .unwrap();
    assert_eq!((held.i, held.output), (10, 5));
    assert!(held.saturated);
    let inward = pid
        .step_with_limits(external(-2, 0, 1_000_000), Limits::new(-5, 5))
        .unwrap();
    assert_eq!((inward.i, inward.output), (8, 5));
    assert!(!inward.anti_windup_active);
    let negative = pid
        .step_with_limits(external(-30, 0, 1_000_000), Limits::new(-5, 5))
        .unwrap();
    assert_eq!((negative.i, negative.output), (-5, -5));
    assert!(negative.anti_windup_active);
}
