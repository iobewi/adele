//! ATT-03 initial gyro offset estimation: C08-C10, C12, C13 and supervision.
//!
//! Expected means and durations are computed by independent f64/i128 oracles
//! from the synthetic sequences, never by production code.

use attitude_estimator::{
    AccelCalibration, AccelerationAid, AngularVelocity, Calibration, CalibrationTiming, Calibrator,
    GyroBiasRejection as R, GyroBiasState as St, GyroCalibration, Immobility,
    ImmobilizationAssertion, InertialSample, InvalidTiming, Measurement, SampleTime, SpecificForce,
    Unavailable, MAX_CALIBRATION_SAMPLES,
};

const ASSERT: ImmobilizationAssertion =
    ImmobilizationAssertion::caller_asserts_physical_immobilization();
const UPRIGHT: [i32; 3] = [0, 0, 1_000_000];

type Signal = Box<dyn Fn(usize) -> [i32; 3]>;
type Disturbance = Box<dyn Fn(&mut Calibrator, u64)>;

fn sample(t: u64, accel: [i32; 3], gyro: [i32; 3]) -> InertialSample {
    InertialSample {
        sample_time: SampleTime::from_us(t),
        specific_force: Measurement::Available(SpecificForce::from_ug(accel).unwrap()),
        angular_velocity: Measurement::Available(AngularVelocity::from_mdeg_s(gyro).unwrap()),
        acceleration_aid: AccelerationAid::Absent,
    }
}

fn base_calibration() -> Calibration {
    Calibration::new(
        AccelCalibration::new([1_000, -2_000, 3_000], [1_000_000, 1_000_000, 1_000_000]).unwrap(),
        GyroCalibration::new([11, -22, 33], [950_000, 1_000_000, 1_050_000]).unwrap(),
    )
}

fn start(cal: Calibration) -> Calibrator {
    let mut c = Calibrator::new(cal);
    c.begin_gyro_bias(ASSERT, CalibrationTiming::REFERENCE);
    c
}

/// Independent oracle: f64 mean rounded half away from zero.
fn mean_oracle(samples: &[[i32; 3]]) -> [i32; 3] {
    let n = samples.len() as f64;
    [0, 1, 2].map(|axis| {
        let sum: f64 = samples.iter().map(|s| f64::from(s[axis])).sum();
        (sum / n).round() as i32
    })
}

/// Feed a sequence; return the final state and the gyro values accepted.
fn run(
    c: &mut Calibrator,
    times: &[u64],
    accel: impl Fn(usize) -> [i32; 3],
    gyro: impl Fn(usize) -> [i32; 3],
) -> (St, usize) {
    let mut state = c.state();
    for (k, &t) in times.iter().enumerate() {
        state = c.observe(&sample(t, accel(k), gyro(k)), Immobility::Maintained);
        if state != St::Collecting {
            return (state, k + 1);
        }
    }
    (state, times.len())
}

fn regular(start_us: u64, dt: u64, n: usize) -> Vec<u64> {
    (0..n as u64).map(|k| start_us + k * dt).collect()
}

#[test]
fn c08_constant_bias_is_estimated_exactly_and_scales_are_unchanged() {
    let bias = [123, -456, 7_890];
    let cal = base_calibration();
    let mut c = start(cal);
    let times = regular(1_000_000, 2_404, 2_000);
    let (state, used) = run(&mut c, &times, |_| UPRIGHT, |_| bias);
    assert_eq!(state, St::Accepted);
    // First timestamp with elapsed >= 2 s: ceil(2e6 / 2404) + 1 samples.
    assert_eq!(used, 833);
    let report = c.report();
    assert_eq!(report.accepted_samples, 833);
    assert_eq!(report.observed_duration_us, 832 * 2_404);
    assert_eq!(report.estimated_offsets_mdeg_s, Some(bias));
    assert_eq!(c.calibration().gyro().offsets_mdeg_s(), bias);
    assert_eq!(c.calibration().gyro().scales_ppm(), cal.gyro().scales_ppm());
    assert_eq!(c.calibration().accel(), cal.accel());
}

#[test]
fn c08_noisy_bias_matches_the_oracle_mean_within_rounding() {
    // Deterministic bounded noise, +/-400 mdeg/s peak-to-peak 800 <= 1000.
    let bias = [-1_234, 2_345, -17_000];
    let noise = |k: usize, axis: usize| (((k * 37 + axis * 101) % 801) as i32) - 400;
    let gyro = |k: usize| [0, 1, 2].map(|axis| bias[axis] + noise(k, axis));
    // Irregular intervals within [1000, 5000].
    let mut times = vec![5_000_000_u64];
    for k in 0..3_000 {
        let dt = 1_000 + ((k * 7_919) % 4_001) as u64;
        times.push(times.last().unwrap() + dt);
    }
    let mut c = start(base_calibration());
    let (state, used) = run(&mut c, &times, |_| UPRIGHT, gyro);
    assert_eq!(state, St::Accepted);
    let accepted: Vec<[i32; 3]> = (0..used).map(gyro).collect();
    let oracle = mean_oracle(&accepted);
    let estimate = c.report().estimated_offsets_mdeg_s.unwrap();
    assert_eq!(estimate, oracle);
    // Rounding error <= 0.5 mdeg/s versus the exact sample mean; the residual
    // versus the injected bias is the noise mean, not an arithmetic error.
    for axis in 0..3 {
        let exact: f64 = accepted.iter().map(|s| f64::from(s[axis])).sum::<f64>() / used as f64;
        assert!((f64::from(estimate[axis]) - exact).abs() <= 0.5);
        assert!((exact - f64::from(bias[axis])).abs() < 10.0);
    }
    // Duration from real timestamps: oracle on the accepted prefix.
    let duration = times[used - 1] - times[0];
    assert!(duration >= 2_000_000 && times[used - 2] - times[0] < 2_000_000);
    assert_eq!(c.report().observed_duration_us, duration);
}

#[test]
fn c08_mean_rounding_ties_away_from_zero() {
    // dt = 4,990 us: the window closes at 402 samples (401 * 4990 >= 2 s).
    // 201 samples of each value give exact means 10.5, -10.5 and 0.5.
    let times = regular(0, 4_990, 1_000);
    let gyro = |k: usize| if k < 201 { [10, -10, 0] } else { [11, -11, 1] };
    let mut c = start(Calibration::IDENTITY);
    let (state, used) = run(&mut c, &times, |_| UPRIGHT, gyro);
    assert_eq!((state, used), (St::Accepted, 402));
    let accepted: Vec<[i32; 3]> = (0..used).map(gyro).collect();
    assert_eq!(mean_oracle(&accepted), [11, -11, 1]);
    assert_eq!(c.report().estimated_offsets_mdeg_s, Some([11, -11, 1]));
    // Just below the tie (one sample less of the larger value): 10.4975...
    let gyro = |k: usize| if k < 202 { [10, -10, 0] } else { [11, -11, 1] };
    let mut c = start(Calibration::IDENTITY);
    run(&mut c, &times, |_| UPRIGHT, gyro);
    assert_eq!(c.report().estimated_offsets_mdeg_s, Some([10, -10, 0]));
}

#[test]
fn c08_acceptance_uses_real_elapsed_time_not_a_nominal_sample_count() {
    for (dt, expected) in [
        (5_000_u64, 401_usize),
        (1_000, 2_001),
        (2_404, 833),
        (4_808, 417),
    ] {
        let mut c = start(Calibration::IDENTITY);
        let times = regular(77, dt, 3_000);
        let (state, used) = run(&mut c, &times, |_| UPRIGHT, |_| [5, 6, 7]);
        assert_eq!((state, used), (St::Accepted, expected), "dt={dt}");
        // One sample earlier the window was still collecting.
        let mut c = start(Calibration::IDENTITY);
        let (state, _) = run(&mut c, &times[..expected - 1], |_| UPRIGHT, |_| [5, 6, 7]);
        assert_eq!(state, St::Collecting, "dt={dt}");
    }
}

#[test]
fn c09_detectable_motion_or_disturbance_is_rejected() {
    use R::*;
    let ok_a = |_| UPRIGHT;
    let ok_g = |_| [100, 200, 300];
    let cases: Vec<(&str, Signal, Signal, R)> = vec![
        (
            "norm high",
            Box::new(|k| if k == 300 { [0, 0, 1_050_001] } else { UPRIGHT }),
            Box::new(ok_g),
            AccelNormOutOfTolerance,
        ),
        (
            "norm low",
            Box::new(|k| if k == 300 { [0, 0, 949_999] } else { UPRIGHT }),
            Box::new(ok_g),
            AccelNormOutOfTolerance,
        ),
        (
            "accel range",
            Box::new(|k| {
                if k == 300 {
                    [30_001, 0, 1_000_000]
                } else {
                    UPRIGHT
                }
            }),
            Box::new(ok_g),
            AccelRangeExceeded,
        ),
        (
            "gyro range",
            Box::new(ok_a),
            Box::new(|k| {
                if k == 300 {
                    [1_101, 200, 300]
                } else {
                    [100, 200, 300]
                }
            }),
            GyroRangeExceeded,
        ),
        // Vector norm 21,213 > 20,000 although every axis is <= 15,000.
        (
            "gyro vector norm",
            Box::new(ok_a),
            Box::new(|_| [15_000, 15_000, 0]),
            GyroNormExceeded,
        ),
        (
            "rotation",
            Box::new(ok_a),
            Box::new(|_| [0, 0, 25_000]),
            GyroNormExceeded,
        ),
    ];
    for (name, accel, gyro, reason) in cases {
        let cal = Calibration::IDENTITY;
        let mut c = start(cal);
        let (state, _) = run(&mut c, &regular(0, 2_404, 2_000), &accel, &gyro);
        assert_eq!(state, St::Rejected(reason), "{name}");
        assert_eq!(c.calibration(), cal, "{name}");
        assert_eq!(c.report().estimated_offsets_mdeg_s, None, "{name}");
    }
    // Inclusive boundaries are accepted.
    let boundary_a = |k: usize| match k % 3 {
        0 => [0, 0, 1_050_000],
        1 => [30_000, 0, 1_049_571], // norm 1.05e6 - eps, x range 30,000
        _ => [0, 0, 1_020_000],
    };
    let boundary_g = |k: usize| {
        if k.is_multiple_of(2) {
            [0, 0, 19_000]
        } else {
            [1_000, 0, 18_000]
        }
    };
    let mut c = start(Calibration::IDENTITY);
    let (state, _) = run(&mut c, &regular(0, 2_404, 2_000), boundary_a, boundary_g);
    assert_eq!(state, St::Accepted);
    // Norm exactly 20,000 (12,000, 16,000, 0) and exactly 0.95 g are accepted.
    let mut c = start(Calibration::IDENTITY);
    let (state, _) = run(
        &mut c,
        &regular(0, 2_404, 2_000),
        |_| [0, 570_000, 760_000],
        |_| [12_000, 16_000, 0],
    );
    assert_eq!(state, St::Accepted);
    assert_eq!(
        c.report().estimated_offsets_mdeg_s,
        Some([12_000, 16_000, 0])
    );
}

#[test]
fn c09_checks_use_documented_measurements() {
    // The accelerometer norm uses CORRECTED values: a raw 1.2 g vector that
    // the known calibration maps to 1 g is accepted, the converse rejected.
    let cal = Calibration::IDENTITY
        .with_accel(AccelCalibration::new([0, 0, 200_000], [1_000_000; 3]).unwrap());
    let mut c = start(cal);
    let (state, _) = run(
        &mut c,
        &regular(0, 2_404, 2_000),
        |_| [0, 0, 1_200_000],
        |_| [0; 3],
    );
    assert_eq!(state, St::Accepted);
    let mut c = start(cal);
    let (state, _) = run(&mut c, &regular(0, 2_404, 2_000), |_| UPRIGHT, |_| [0; 3]);
    assert_eq!(state, St::Rejected(R::AccelNormOutOfTolerance));
    // The gyro norm is SCALE-ADJUSTED but offset-uncorrected: 21,000 raw at
    // 0.95 scale is 19,950 (accepted although raw > 20,000), and a large known
    // offset does not hide a 21,000 raw rate at unit scale.
    let scaled =
        Calibration::IDENTITY.with_gyro(GyroCalibration::new([0; 3], [950_000; 3]).unwrap());
    let mut c = start(scaled);
    let (state, _) = run(
        &mut c,
        &regular(0, 2_404, 2_000),
        |_| UPRIGHT,
        |_| [0, 0, 21_000],
    );
    // Mean 21,000 exceeds the +/-20,000 offset domain.
    assert_eq!(state, St::Rejected(R::OffsetOutOfRange));
    assert_eq!(c.calibration(), scaled);
    let offset = Calibration::IDENTITY
        .with_gyro(GyroCalibration::new([0, 0, 20_000], [1_000_000; 3]).unwrap());
    let mut c = start(offset);
    let (state, _) = run(
        &mut c,
        &regular(0, 2_404, 2_000),
        |_| UPRIGHT,
        |_| [0, 0, 20_001],
    );
    assert_eq!(state, St::Rejected(R::GyroNormExceeded));
    // Estimated offsets are means of SOURCE rates, independent of the scale.
    let mut c = start(scaled);
    let (state, _) = run(
        &mut c,
        &regular(0, 2_404, 2_000),
        |_| UPRIGHT,
        |_| [100, -200, 19_000],
    );
    assert_eq!(state, St::Accepted);
    assert_eq!(c.calibration().gyro().offsets_mdeg_s(), [100, -200, 19_000]);
    assert_eq!(c.calibration().gyro().scales_ppm(), [950_000; 3]);
}

#[test]
fn c10_temporal_contract() {
    let base = || start(Calibration::IDENTITY);
    let feed = |c: &mut Calibrator, t: u64| {
        c.observe(&sample(t, UPRIGHT, [1, 2, 3]), Immobility::Maintained)
    };
    // Repeated timestamp.
    let mut c = base();
    feed(&mut c, 10_000);
    assert_eq!(feed(&mut c, 10_000), St::Rejected(R::RepeatedTimestamp));
    // Regression.
    let mut c = base();
    feed(&mut c, 10_000);
    assert_eq!(feed(&mut c, 9_999), St::Rejected(R::TimeRegression));
    // Interval boundaries for REFERENCE [1000, 5000]: inclusive.
    for (dt, ok) in [
        (999_u64, false),
        (1_000, true),
        (5_000, true),
        (5_001, false),
    ] {
        let mut c = base();
        feed(&mut c, 10_000);
        let state = feed(&mut c, 10_000 + dt);
        if ok {
            assert_eq!(state, St::Collecting, "dt={dt}");
        } else {
            assert_eq!(
                state,
                St::Rejected(R::IntervalOutOfRange { interval_us: dt })
            );
        }
    }
    // Two consecutive missing samples at 416 Hz (7,212 us gap) break the window.
    let mut c = base();
    feed(&mut c, 0);
    feed(&mut c, 2_404);
    assert_eq!(
        feed(&mut c, 2_404 * 4),
        St::Rejected(R::IntervalOutOfRange { interval_us: 7_212 })
    );
    // Timing configuration domain [500, 10,000].
    assert_eq!(CalibrationTiming::new(499, 5_000), Err(InvalidTiming));
    assert_eq!(CalibrationTiming::new(500, 10_001), Err(InvalidTiming));
    assert_eq!(CalibrationTiming::new(3_000, 2_000), Err(InvalidTiming));
    let hard = CalibrationTiming::new(500, 10_000).unwrap();
    assert_eq!(
        (hard.min_interval_us(), hard.max_interval_us()),
        (500, 10_000)
    );
    // Maximum sample count: at the 500 us minimum the window is accepted at
    // exactly 4,001 samples; later samples are ignored, never accumulated.
    let mut c = Calibrator::new(Calibration::IDENTITY);
    c.begin_gyro_bias(ASSERT, CalibrationTiming::new(500, 500).unwrap());
    let (state, used) = run(&mut c, &regular(0, 500, 5_000), |_| UPRIGHT, |_| [1, 2, 3]);
    assert_eq!(
        (state, used),
        (St::Accepted, MAX_CALIBRATION_SAMPLES as usize)
    );
    assert_eq!(c.report().accepted_samples, MAX_CALIBRATION_SAMPLES);
    assert_eq!(feed(&mut c, 10_000_000), St::Accepted);
    assert_eq!(c.report().accepted_samples, MAX_CALIBRATION_SAMPLES);
    // Large absolute timestamps.
    let mut c = base();
    let times = regular(u64::MAX - 3_000_000, 5_000, 401);
    assert_eq!(
        run(&mut c, &times, |_| UPRIGHT, |_| [1, 2, 3]).0,
        St::Accepted
    );
}

#[test]
fn c10_c11_unavailable_saturated_and_interrupted_samples_reject() {
    let statuses = [
        (Measurement::Missing, Unavailable::Missing),
        (Measurement::Saturated, Unavailable::Saturated),
        (Measurement::Invalid, Unavailable::Invalid),
    ];
    for (status, expected) in statuses {
        let mut c = start(Calibration::IDENTITY);
        run(&mut c, &regular(0, 2_404, 10), |_| UPRIGHT, |_| [1, 2, 3]);
        let mut s = sample(10 * 2_404, UPRIGHT, [1, 2, 3]);
        s.angular_velocity = status;
        assert_eq!(
            c.observe(&s, Immobility::Maintained),
            St::Rejected(R::GyroUnavailable(expected))
        );
        let mut c = start(Calibration::IDENTITY);
        let mut s = sample(0, UPRIGHT, [1, 2, 3]);
        s.specific_force = match expected {
            Unavailable::Missing => Measurement::Missing,
            Unavailable::Saturated => Measurement::Saturated,
            _ => Measurement::Invalid,
        };
        assert_eq!(
            c.observe(&s, Immobility::Maintained),
            St::Rejected(R::AccelUnavailable(expected))
        );
        assert_eq!(c.report().accepted_samples, 0);
    }
    // Interruption of the immobilization declaration, even with clean data.
    let mut c = start(Calibration::IDENTITY);
    run(&mut c, &regular(0, 2_404, 500), |_| UPRIGHT, |_| [1, 2, 3]);
    let s = sample(500 * 2_404, UPRIGHT, [1, 2, 3]);
    assert_eq!(
        c.observe(&s, Immobility::Interrupted),
        St::Rejected(R::ImmobilizationInterrupted)
    );
    assert_eq!(c.report().accepted_samples, 500);
}

#[test]
fn c12_rejected_windows_preserve_previous_parameters() {
    let previous = base_calibration();
    let disturbances: [(usize, Disturbance); 4] = [
        (
            100,
            Box::new(|c, t| {
                c.observe(&sample(t, UPRIGHT, [5_000, 0, 0]), Immobility::Maintained);
            }),
        ),
        (
            700,
            Box::new(|c, t| {
                c.observe(
                    &sample(t, [0, 0, 1_100_000], [0; 3]),
                    Immobility::Maintained,
                );
            }),
        ),
        (
            832,
            Box::new(|c, t| {
                c.observe(&sample(t, UPRIGHT, [0; 3]), Immobility::Interrupted);
            }),
        ),
        (400, Box::new(|c, _| c.abort())),
    ];
    for (at, disturb) in disturbances {
        let mut c = start(previous);
        run(
            &mut c,
            &regular(0, 2_404, at),
            |_| UPRIGHT,
            |_| [900, -900, 900],
        );
        assert_eq!(c.state(), St::Collecting);
        disturb(&mut c, at as u64 * 2_404);
        assert!(matches!(c.state(), St::Rejected(_)));
        assert_eq!(c.calibration(), previous);
        assert_eq!(c.report().calibration, previous);
        assert_eq!(c.report().estimated_offsets_mdeg_s, None);
        // Samples after a rejection are ignored; a new explicit start is needed.
        assert!(matches!(
            c.observe(&sample(10_000_000, UPRIGHT, [0; 3]), Immobility::Maintained),
            St::Rejected(_)
        ));
        c.begin_gyro_bias(ASSERT, CalibrationTiming::REFERENCE);
        let (state, _) = run(
            &mut c,
            &regular(20_000_000, 2_404, 2_000),
            |_| UPRIGHT,
            |_| [900, -900, 900],
        );
        assert_eq!(state, St::Accepted);
        assert_eq!(c.calibration().gyro().offsets_mdeg_s(), [900, -900, 900]);
        assert_eq!(
            c.calibration().gyro().scales_ppm(),
            previous.gyro().scales_ppm()
        );
        assert_eq!(c.calibration().accel(), previous.accel());
    }
    // Replacing known parameters during a window rejects that window.
    let mut c = start(previous);
    run(&mut c, &regular(0, 2_404, 100), |_| UPRIGHT, |_| [0; 3]);
    c.replace_calibration(Calibration::IDENTITY);
    assert_eq!(c.state(), St::Rejected(R::CalibrationReplaced));
    assert_eq!(c.calibration(), Calibration::IDENTITY);
    // An idle calibrator ignores samples and keeps its parameters.
    let mut c = Calibrator::new(previous);
    assert_eq!(
        c.observe(&sample(0, UPRIGHT, [7, 7, 7]), Immobility::Maintained),
        St::Idle
    );
    assert_eq!(c.calibration(), previous);
    assert_eq!(c.report().accepted_samples, 0);
}

#[test]
fn replacing_calibration_discards_session_evidence_in_all_states() {
    let previous = base_calibration();
    let timing = CalibrationTiming::new(1_500, 3_000).unwrap();
    let bias = [900, -900, 900];

    for initial in [
        St::Idle,
        St::Collecting,
        St::Accepted,
        St::Rejected(R::Aborted),
    ] {
        let mut c = Calibrator::new(previous);
        if initial != St::Idle {
            c.begin_gyro_bias(ASSERT, timing);
            let count = if initial == St::Accepted { 2_000 } else { 100 };
            run(&mut c, &regular(0, 2_404, count), |_| UPRIGHT, |_| bias);
            if initial == St::Rejected(R::Aborted) {
                c.abort();
            }
            assert!(c.report().accepted_samples > 0);
        }
        assert_eq!(c.state(), initial);
        if initial == St::Accepted {
            assert_eq!(c.report().estimated_offsets_mdeg_s, Some(bias));
            assert_eq!(c.calibration().gyro().offsets_mdeg_s(), bias);
        }

        let retained_timing = c.report().timing;
        c.replace_calibration(Calibration::IDENTITY);
        let expected = if initial == St::Collecting {
            St::Rejected(R::CalibrationReplaced)
        } else {
            St::Idle
        };
        let report = c.report();
        assert_eq!(c.state(), expected);
        assert_eq!(report.state, expected);
        assert_eq!(c.calibration(), Calibration::IDENTITY);
        assert_eq!(report.calibration, Calibration::IDENTITY);
        assert_eq!(report.timing, retained_timing);
        assert_eq!(report.accepted_samples, 0);
        assert_eq!(report.observed_duration_us, 0);
        assert_eq!(report.first_sample, None);
        assert_eq!(report.last_sample, None);
        assert_eq!(report.gyro_min_mdeg_s, None);
        assert_eq!(report.gyro_max_mdeg_s, None);
        assert_eq!(report.accel_min_ug, None);
        assert_eq!(report.accel_max_ug, None);
        assert_eq!(report.estimated_offsets_mdeg_s, None);

        // A sample alone cannot restore the previous session or its estimate.
        let observation = sample(10_000_000, UPRIGHT, bias);
        assert_eq!(c.observe(&observation, Immobility::Maintained), expected);
        assert_eq!(c.report(), report);
        assert_eq!(
            c.correct(&observation)
                .angular_velocity
                .available()
                .unwrap()
                .mdeg_s(),
            bias
        );
    }
}

#[test]
fn replacing_with_identical_parameters_still_requires_new_session() {
    let mut c = start(base_calibration());
    let bias = [900, -900, 900];
    let (state, _) = run(&mut c, &regular(0, 2_404, 2_000), |_| UPRIGHT, |_| bias);
    assert_eq!(state, St::Accepted);
    let known = c.calibration();
    c.replace_calibration(known);
    assert_eq!(c.state(), St::Idle);
    assert_eq!(c.report().estimated_offsets_mdeg_s, None);
    assert_eq!(c.report().accepted_samples, 0);
    assert_eq!(c.calibration(), known);

    c.begin_gyro_bias(ASSERT, CalibrationTiming::REFERENCE);
    let next_bias = [100, -200, 300];
    let (state, _) = run(
        &mut c,
        &regular(10_000_000, 2_404, 2_000),
        |_| UPRIGHT,
        |_| next_bias,
    );
    assert_eq!(state, St::Accepted);
    assert_eq!(c.report().estimated_offsets_mdeg_s, Some(next_bias));
    assert_eq!(c.calibration().gyro().offsets_mdeg_s(), next_bias);
    assert_eq!(
        c.calibration().gyro().scales_ppm(),
        known.gyro().scales_ppm()
    );
    assert_eq!(c.calibration().accel(), known.accel());
}

#[test]
fn supervision_report_is_coherent_during_collection() {
    let mut c = start(base_calibration());
    let gyro = |k: usize| [100 + (k % 7) as i32, -50 - (k % 5) as i32, (k % 3) as i32];
    let accel = |k: usize| [(k % 11) as i32 * 10, -((k % 13) as i32) * 10, 1_000_000];
    let (state, used) = run(&mut c, &regular(1_000, 2_000, 300), accel, gyro);
    assert_eq!((state, used), (St::Collecting, 300));
    let r = c.report();
    assert_eq!(r.state, St::Collecting);
    assert_eq!(r.accepted_samples, 300);
    assert_eq!(r.observed_duration_us, 299 * 2_000);
    assert_eq!(r.first_sample, Some(SampleTime::from_us(1_000)));
    assert_eq!(
        r.last_sample,
        Some(SampleTime::from_us(1_000 + 299 * 2_000))
    );
    assert_eq!(r.gyro_min_mdeg_s, Some([100, -54, 0]));
    assert_eq!(r.gyro_max_mdeg_s, Some([106, -50, 2]));
    // Corrected accelerometer extrema (offsets 1000, -2000, 3000 subtracted).
    assert_eq!(r.accel_min_ug, Some([-1_000, 2_000 - 120, 997_000]));
    assert_eq!(r.accel_max_ug, Some([-1_000 + 100, 2_000, 997_000]));
    assert_eq!(r.estimated_offsets_mdeg_s, None);
    assert_eq!(r.timing, CalibrationTiming::REFERENCE);
    assert_eq!(r.calibration, base_calibration());
}

#[test]
fn c13_bounded_footprint_without_allocation() {
    use core::mem::size_of;
    // Host layout guard; the crate is no_std without alloc (checked by build).
    let sizes = (
        size_of::<Calibrator>(),
        size_of::<Calibration>(),
        size_of::<attitude_estimator::GyroBiasReport>(),
    );
    println!(
        "host size: Calibrator={}, Calibration={}, GyroBiasReport={}",
        sizes.0, sizes.1, sizes.2
    );
    assert!(sizes.0 <= 256 && sizes.1 <= 64 && sizes.2 <= 256);
}
