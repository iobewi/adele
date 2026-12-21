//! Targeted regression coverage for independent review observations O1-O3.

use pid_core::{
    Derivative, Gain, Gains, Limits, Pid, PidConfig, PidError, Sample, TransitionOutcome,
    TransitionPolicy,
};

const ZERO: Gain = Gain::new(0, 1);
const ONE: Gain = Gain::new(1, 1);
const OUTPUT: Limits = Limits::new(-400, 400);

fn gains(kp: Gain, ki: Gain, kd: Gain) -> Gains {
    Gains { kp, ki, kd }
}

fn regulator(gains: Gains, integral_limits: Limits) -> Pid {
    Pid::new(PidConfig {
        gains,
        output_limits: OUTPUT,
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
fn reactivation_takes_precedence_over_feasible_bumpless_tracking() {
    // O1: both outputs are unsaturated, and a tracking offset would fit
    // within the integral limits. Re-enabling Ki must nevertheless start at zero.
    for sign in [-1, 1] {
        let old = gains(ONE, ZERO, ZERO);
        let new = gains(Gain::new(3, 5), ONE, ZERO);
        let mut pid = regulator(old, OUTPUT);
        let input = sample(sign * 100, 1_000_000);
        let before = pid.step(input).unwrap();
        assert_eq!(before.output, sign * 100);
        assert!(!before.saturated);
        let actual = pid.update_gains_bumpless(new, input, OUTPUT).unwrap();
        let transition = actual.transition.unwrap();
        assert_eq!(transition.old_output, sign * 100);
        assert_eq!(transition.old_unsaturated, i128::from(sign * 100));
        assert_eq!(transition.policy, TransitionPolicy::TrackUnsaturated);
        assert_eq!(
            transition.outcome,
            TransitionOutcome::TrackingUnavailableIntegral
        );
        assert_eq!(transition.preserved_numerator, 0);
        assert_eq!(transition.tracking_offset_numerator, 0);
        assert_eq!(actual.integral_numerator, 0);
        assert_eq!(actual.i, 0);
        assert_eq!(actual.output, sign * 60);
        assert!(!actual.saturated);
        let next = pid.step(sample(sign, 1_000_000)).unwrap();
        assert_eq!(next.i, sign);
    }
}

#[test]
fn integral_numerator_respects_exact_asymmetric_endpoints() {
    // O2: check the numerator itself at, just inside and one unit beyond each
    // endpoint. A fractional overshoot would be hidden by integer I truncation.
    let limits = Limits::new(-2, 3);
    for bound in [limits.min, limits.max] {
        let mut pid = regulator(gains(ZERO, Gain::new(1, 3), ZERO), limits);
        let sign = bound.signum();
        let exact = i128::from(bound) * 3_000_000;
        let endpoint = pid.step(sample(bound * 3, 1_000_000)).unwrap();
        assert_eq!(endpoint.integral_numerator, exact);
        assert_eq!(endpoint.i, bound);
        assert!(!endpoint.integral_clamped);
        assert!(!endpoint.anti_windup_active);
        assert!(!endpoint.saturated);

        let outside = pid.step(sample(sign, 1)).unwrap();
        assert_eq!(outside.integral_numerator, exact);
        assert_eq!(outside.i, bound);
        assert!(outside.integral_clamped);
        assert!(!outside.anti_windup_active);
        assert!(!outside.saturated);

        let inside = pid.step(sample(-sign, 1)).unwrap();
        assert_eq!(inside.integral_numerator, exact - i128::from(sign));
        assert_eq!(inside.i, bound - sign);
        assert!(!inside.integral_clamped);
        assert!(!inside.anti_windup_active);
        assert!(!inside.saturated);

        let restored = pid.step(sample(sign, 1)).unwrap();
        assert_eq!(restored.integral_numerator, exact);
        assert!(!restored.integral_clamped);
    }
}

#[test]
fn limiting_flags_distinguish_integral_clamping_anti_windup_and_saturation() {
    // O2: independent observable flags, including simultaneous integral
    // clamping and anti-windup, then saturation without any integration.
    let mut pid = regulator(gains(ZERO, ONE, ZERO), Limits::new(-2, 3));
    let limited = pid
        .step_with_limits(sample(10, 1_000_000), Limits::new(-1, 1))
        .unwrap();
    assert_eq!(limited.integral_numerator, 1_000_000);
    assert_eq!(limited.output, 1);
    assert!(limited.integral_clamped);
    assert!(limited.anti_windup_active);
    assert!(!limited.saturated);

    let held = pid
        .step_with_limits(sample(0, 1), Limits::new(-1, 0))
        .unwrap();
    assert_eq!(held.integral_numerator, 1_000_000);
    assert_eq!(held.unsaturated, 1);
    assert_eq!(held.output, 0);
    assert!(!held.integral_clamped);
    assert!(!held.anti_windup_active);
    assert!(held.saturated);

    let outward = pid
        .step_with_limits(sample(1, 1_000_000), Limits::new(-1, 0))
        .unwrap();
    assert_eq!(outward.integral_numerator, 1_000_000);
    assert!(!outward.integral_clamped);
    assert!(outward.anti_windup_active);
    assert!(outward.saturated);
}

#[test]
fn transitions_report_immediately_preceding_gain_triple() {
    // O3: distinguish old, current and next gain triples in each transition.
    // Including all denominators detects stale, partial or substituted fields.
    let first = gains(Gain::new(1, 2), Gain::new(3, 4), Gain::new(5, 6));
    let second = gains(Gain::new(7, 8), Gain::new(9, 10), Gain::new(11, 12));
    let third = gains(Gain::new(13, 14), Gain::new(15, 16), Gain::new(17, 18));
    let mut pid = regulator(first, OUTPUT);
    let input = sample(10, 1);
    pid.step(input).unwrap();

    let changed = pid.update_gains(second, input, OUTPUT).unwrap();
    assert_eq!(changed.gains, second);
    assert_eq!(changed.transition.unwrap().previous_gains, first);
    assert_eq!(pid.last_snapshot(), Some(&changed));

    let invalid = gains(Gain::new(1, 0), ONE, ZERO);
    assert_eq!(
        pid.update_gains(invalid, input, OUTPUT),
        Err(PidError::InvalidGain)
    );
    assert_eq!(pid.last_snapshot(), Some(&changed));
    assert_eq!(pid.config().gains, second);

    let normal = pid.step(input).unwrap();
    assert_eq!(normal.gains, second);
    assert_eq!(normal.transition, None);

    let changed = pid.update_gains_bumpless(third, input, OUTPUT).unwrap();
    assert_eq!(changed.gains, third);
    assert_eq!(changed.transition.unwrap().previous_gains, second);
    assert_eq!(pid.config().gains, third);
    assert_eq!(pid.last_snapshot(), Some(&changed));
}

#[test]
fn transition_reports_active_gains_before_first_step_and_after_reset() {
    // M30c: the previous gains must come from the active configuration,
    // even when there is no previously accepted sample or snapshot.
    let first = gains(Gain::new(1, 2), Gain::new(3, 4), Gain::new(5, 6));
    let second = gains(Gain::new(7, 8), Gain::new(9, 10), Gain::new(11, 12));
    let third = gains(Gain::new(13, 14), Gain::new(15, 16), Gain::new(17, 18));
    let input = sample(10, 1);

    for track in [false, true] {
        let mut pid = regulator(first, OUTPUT);
        assert_eq!(pid.last_snapshot(), None);
        let change = if track {
            pid.update_gains_bumpless(second, input, OUTPUT)
        } else {
            pid.update_gains(second, input, OUTPUT)
        }
        .unwrap();
        assert_eq!(change.transition.unwrap().previous_gains, first);
        assert_eq!(change.gains, second);

        pid.reset();
        assert_eq!(pid.last_snapshot(), None);
        assert_eq!(pid.config().gains, second);
        let change = if track {
            pid.update_gains_bumpless(third, input, OUTPUT)
        } else {
            pid.update_gains(third, input, OUTPUT)
        }
        .unwrap();
        assert_eq!(change.transition.unwrap().previous_gains, second);
        assert_eq!(change.gains, third);
    }
}
