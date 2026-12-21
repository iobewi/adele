use pid_core::{
    Derivative, Gain, Gains, Limits, Pid, PidConfig, PidError, Sample, TransitionOutcome,
    TransitionPolicy,
};

const ZERO: Gain = Gain::new(0, 1);
const ONE: Gain = Gain::new(1, 1);
const LIMITS: Limits = Limits::new(-400, 400);

fn gains(kp: Gain, ki: Gain, kd: Gain) -> Gains {
    Gains { kp, ki, kd }
}

fn pid(gains: Gains, integral_limits: Limits) -> Pid {
    Pid::new(PidConfig {
        gains,
        output_limits: LIMITS,
        integral_limits,
        min_dt_us: 1,
        max_dt_us: 1_000_000,
    })
    .unwrap()
}

fn sample(error: i32, elapsed_us: u32) -> Sample {
    Sample {
        error,
        elapsed_us,
        derivative: Derivative::External(0),
    }
}

#[test]
fn saturated_old_command_never_injects_integral_ce1() {
    for sign in [-1, 1] {
        for track in [false, true] {
            let mut regulator = pid(gains(Gain::new(10, 1), ONE, ZERO), LIMITS);
            let input = sample(sign * 100, 1);
            let new = gains(ONE, ONE, ZERO);
            let result = if track {
                regulator.update_gains_bumpless(new, input, LIMITS)
            } else {
                regulator.update_gains(new, input, LIMITS)
            }
            .unwrap();
            let t = result.transition.unwrap();
            assert_eq!(t.old_output, sign * 400);
            assert_eq!(result.output, sign * 100);
            assert_eq!(result.integral_numerator, 0);
            assert_eq!(t.tracking_offset_numerator, 0);
            assert_eq!(
                t.outcome,
                if track {
                    TransitionOutcome::TrackingUnavailableSaturation
                } else {
                    TransitionOutcome::Preserved
                }
            );
            assert_eq!(regulator.step(sample(0, 1)).unwrap().output, 0);
        }
    }
}

#[test]
fn tracking_is_explicit_and_never_uses_clipped_offset() {
    for (bound, kp, expected, outcome) in [
        (400, Gain::new(3, 5), 100, TransitionOutcome::Tracked),
        (
            5,
            Gain::new(3, 5),
            60,
            TransitionOutcome::TrackingUnavailableBounds,
        ),
        (
            400,
            Gain::new(10, 1),
            400,
            TransitionOutcome::TrackingUnavailableSaturation,
        ),
        (400, ONE, 100, TransitionOutcome::TrackingUnnecessary),
    ] {
        let mut regulator = pid(gains(ONE, ONE, ZERO), Limits::new(-bound, bound));
        let result = regulator
            .update_gains_bumpless(gains(kp, ONE, ZERO), sample(100, 1), LIMITS)
            .unwrap();
        let t = result.transition.unwrap();
        assert_eq!(result.output, expected);
        assert_eq!(t.policy, TransitionPolicy::TrackUnsaturated);
        assert_eq!(t.outcome, outcome);
        if outcome != TransitionOutcome::Tracked {
            assert_eq!(t.tracking_offset_numerator, 0);
        } else {
            assert_eq!(result.i, 40);
            assert_eq!(
                t.preserved_numerator + t.tracking_offset_numerator,
                result.integral_numerator
            );
        }
    }
    let mut regulator = pid(gains(ONE, ONE, ZERO), LIMITS);
    let result = regulator
        .update_gains(gains(Gain::new(3, 5), ONE, ZERO), sample(100, 1), LIMITS)
        .unwrap();
    assert_eq!(result.output, 60);
    assert_eq!(result.i, 0);
}

#[test]
fn integrates_once_old_ki_and_commits_new_configuration() {
    let mut regulator = pid(gains(ZERO, ONE, ZERO), LIMITS);
    let new = gains(ZERO, Gain::new(2, 1), ZERO);
    let result = regulator
        .update_gains(new, sample(4, 1_000_000), LIMITS)
        .unwrap();
    assert_eq!(result.i, 4);
    assert_eq!(result.gains, new);
    assert_eq!(regulator.config().gains, new);
    assert_eq!(regulator.step(sample(4, 1_000_000)).unwrap().i, 12);
    assert_eq!(regulator.last_snapshot().unwrap().transition, None);
}

#[test]
fn disabling_and_reenabling_integral_clears_state() {
    let mut regulator = pid(gains(ZERO, ONE, ZERO), LIMITS);
    regulator.step(sample(5, 1_000_000)).unwrap();
    let disabled = regulator
        .update_gains_bumpless(gains(ONE, ZERO, ZERO), sample(0, 1), LIMITS)
        .unwrap();
    assert_eq!(disabled.integral_numerator, 0);
    assert_eq!(
        disabled.transition.unwrap().outcome,
        TransitionOutcome::TrackingUnavailableIntegral
    );
    let enabled = regulator
        .update_gains_bumpless(gains(ONE, ONE, ZERO), sample(4, 1_000_000), LIMITS)
        .unwrap();
    assert_eq!(enabled.integral_numerator, 0);
    assert_eq!(regulator.step(sample(4, 1_000_000)).unwrap().i, 4);
}

#[test]
fn repeated_gain_changes_preserve_whole_integral_at_zero_error() {
    for sign in [-1, 1] {
        let mut regulator = pid(gains(ZERO, Gain::new(7, 11), ZERO), LIMITS);
        let first = regulator.step(sample(sign * 101, 991_337)).unwrap();
        let expected = first.i;
        let mut previous = first.integral_numerator;
        let mut previous_d = first.integral_denominator;
        for n in 1..=10_000 {
            let g = gains(
                Gain::new(n % 53, 13),
                Gain::new(1 + n % 23, 1 + (n * 71) % 991),
                Gain::new(n % 37, 17),
            );
            let actual = regulator.update_gains(g, sample(0, 1), LIMITS).unwrap();
            // The chosen test range permits direct multiplication as an oracle.
            assert_eq!(
                actual.integral_numerator,
                previous * actual.integral_denominator / previous_d
            );
            assert_eq!(actual.i, expected);
            assert_eq!(actual.transition.unwrap().tracking_offset_numerator, 0);
            previous = actual.integral_numerator;
            previous_d = actual.integral_denominator;
        }
    }
}

#[test]
fn large_denominator_rescaling_works_at_integral_bound() {
    let mut regulator = pid(gains(ZERO, Gain::new(i32::MAX, i32::MAX), ZERO), LIMITS);
    let first = regulator.step(sample(i32::MAX, 1_000_000)).unwrap();
    assert_eq!(first.i, 400);
    let changed = regulator
        .update_gains(
            gains(ZERO, Gain::new(1, i32::MAX - 1), ZERO),
            sample(0, 1),
            LIMITS,
        )
        .unwrap();
    assert_eq!(changed.i, 400);
    assert_eq!(
        changed.integral_numerator,
        400 * changed.integral_denominator
    );
}

#[test]
fn invalid_transition_is_atomic_and_derivative_uses_same_previous_error() {
    let mut regulator = pid(gains(ZERO, ZERO, ONE), LIMITS);
    regulator.step(sample(0, 1)).unwrap();
    let saved = regulator.clone();
    let new = gains(ONE, ONE, Gain::new(2, 1));
    let input = Sample {
        derivative: Derivative::Calculated,
        ..sample(10, 1_000_000)
    };
    for (g, s, l, err) in [
        (
            gains(ONE, Gain::new(1, 0), ONE),
            input,
            LIMITS,
            PidError::InvalidGain,
        ),
        (new, sample(10, 0), LIMITS, PidError::InvalidInterval),
        (
            new,
            input,
            Limits::new(-401, 400),
            PidError::InvalidEffectiveLimits,
        ),
    ] {
        assert_eq!(regulator.update_gains(g, s, l), Err(err));
        assert_eq!(regulator, saved);
        assert_eq!(regulator.update_gains_bumpless(g, s, l), Err(err));
        assert_eq!(regulator, saved);
    }
    let changed = regulator.update_gains(new, input, LIMITS).unwrap();
    assert_eq!(changed.transition.unwrap().old_unsaturated, 10);
    assert_eq!(changed.d, 20);
    assert_eq!(changed.i, 0);
    assert_eq!(changed.output, 30);
}
