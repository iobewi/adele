//! Independent floating-point and physical oracles for the ATT-06 primitive.
//! Lifecycle and control eligibility are deliberately not asserted here.
use attitude_estimator::*;

const Q30: f64 = (1_u64 << 30) as f64;
const Q40: f64 = (1_u64 << 40) as f64;

fn sample(force: [i32; 3], rate: [i32; 3], us: u64, aid: AccelerationAid) -> BodySample {
    Calibration::IDENTITY.correct_and_mount(
        &InertialSample {
            sample_time: SampleTime::from_us(us),
            specific_force: Measurement::Available(SpecificForce::from_ug(force).unwrap()),
            angular_velocity: Measurement::Available(AngularVelocity::from_mdeg_s(rate).unwrap()),
            acceleration_aid: aid,
        },
        Mounting::IDENTITY,
    )
}
fn hint(a: [i32; 3], us: u64, source: AccelerationSource, e: u32) -> AccelerationAid {
    AccelerationAid::Available(
        AccelerationHint::new(a, SampleTime::from_us(us), source, e).unwrap(),
    )
}
fn up(force: [i32; 3]) -> UpDirection {
    AccelReference::from_sample(&sample(force, [0; 3], 0, AccelerationAid::Absent))
        .unwrap()
        .up()
}
fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn unit(v: [f64; 3]) -> [f64; 3] {
    let n = norm(v);
    v.map(|x| x / n)
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    core::array::from_fn(|i| a[i] - b[i])
}
fn vec(u: UpDirection) -> [f64; 3] {
    unit(u.q30().map(|x| f64::from(x) / Q30))
}
fn angle(a: [f64; 3], b: [f64; 3]) -> f64 {
    (2.0 * (norm(sub(unit(a), unit(b))) / 2.0).min(1.0).asin()).to_degrees()
}
fn score(d: f64, full: f64, zero: f64) -> u32 {
    (((zero - d) / (zero - full)).clamp(0.0, 1.0) * 65536.0).round() as u32
}
fn cfg() -> FusionConfig {
    FusionConfig::new(500_000, HintPolicy::QualifiedIndependent).unwrap()
}

#[test]
fn config_and_interval_bounds() {
    for tau in [0, 99_999, 5_000_001, u32::MAX] {
        assert_eq!(
            FusionConfig::new(tau, HintPolicy::Disabled),
            Err(FusionError::TauOutOfRange)
        );
    }
    for tau in [100_000, 500_000, 5_000_000] {
        let c = FusionConfig::new(tau, HintPolicy::Disabled).unwrap();
        assert_eq!(c.tau_us(), tau);
        let s = sample([0, 0, 1_000_000], [0; 3], 0, AccelerationAid::Absent);
        for dt in [0, 499, 10001, u32::MAX] {
            assert_eq!(
                c.assess(up([0, 0, 1_000_000]), &s, dt),
                Err(FusionError::IntervalOutOfRange)
            );
        }
        for dt in [500, 2404, 10000] {
            let a = c.assess(up([0, 0, 1_000_000]), &s, dt).unwrap();
            assert_eq!(a.correct(65537), Err(FusionError::EffectiveScoreOutOfRange));
            for q in [0, 1, 12345, 32768, 65536] {
                let r = a.correct(q).unwrap();
                assert_eq!(
                    r.weight_q40,
                    (f64::from(dt) / (f64::from(dt) + f64::from(tau)) * f64::from(q) / 65536.0
                        * Q40)
                        .round() as u64
                );
                assert_eq!(r.effective_score_q16, q);
            }
        }
    }
}

#[test]
fn low_reference_gate_and_source_flags() {
    let p = up([0, 0, 1_000_000]);
    for f in [
        [300_000, 0, 1_000_000],
        [0, 0, -1_000_000],
        [0, 0, 1_100_001],
        [0, 0, 1],
        [0, 0, 0],
    ] {
        let a = cfg()
            .assess(p, &sample(f, [0; 3], 0, AccelerationAid::Absent), 2404)
            .unwrap();
        assert!(a.raw_score_q16() < 32768);
        let r = a.correct(65536).unwrap();
        assert_eq!((r.up, r.effective_score_q16, r.weight_q40), (p, 0, 0));
    }
    for (status, err) in [
        (Corrected::Missing, AccelReferenceError::Missing),
        (Corrected::Saturated, AccelReferenceError::Saturated),
        (Corrected::Invalid, AccelReferenceError::Invalid),
        (
            Corrected::OutOfCorrectedDomain,
            AccelReferenceError::OutOfCorrectedDomain,
        ),
    ] {
        let mut s = sample(
            [0, 0, 1_000_000],
            [0; 3],
            0,
            hint([1, 2, 3], 0, AccelerationSource::IndependentlyObserved, 0),
        );
        s.specific_force = status;
        let a = cfg().assess(p, &s, 2404).unwrap();
        assert_eq!(a.reference(), Err(err));
        assert_eq!(a.correct(65536).unwrap().up, p);
    }
    // Exact half-score boundary inclusive; the effective schedule can be less
    // than half during a supervisor-authorized recovery ramp.
    let a = cfg()
        .assess(
            p,
            &sample([0, 0, 1_100_000], [0; 3], 0, AccelerationAid::Absent),
            2404,
        )
        .unwrap();
    assert_eq!(a.raw_score_q16(), 32768);
    assert_eq!(a.correct(65536).unwrap().effective_score_q16, 32768);
    assert_eq!(a.correct(10).unwrap().effective_score_q16, 10);
}

#[test]
fn compensation_and_explicit_rejection_fallbacks() {
    let p = up([0, 0, 1_000_000]);
    let ind = AccelerationSource::IndependentlyObserved;
    let cmd = AccelerationSource::CommandModel;
    let f = [150_000, -200_000, 1_100_000];
    let a = [150_000, -200_000, 100_000];
    let plain = sample(f, [0; 3], 20, AccelerationAid::Absent);
    let fallback = cfg().assess(p, &plain, 2404).unwrap();
    let cases = [
        (
            HintPolicy::Disabled,
            hint(a, 20, ind, 0),
            HintStatus::Rejected(ind, HintRejection::SourceNotEnabled),
        ),
        (
            HintPolicy::QualifiedIndependent,
            hint(a, 20, cmd, 0),
            HintStatus::Rejected(cmd, HintRejection::SourceNotEnabled),
        ),
        (
            HintPolicy::QualifiedIndependent,
            hint(a, 21, ind, 0),
            HintStatus::Rejected(ind, HintRejection::TimestampMismatch),
        ),
        (
            HintPolicy::QualifiedIndependent,
            hint(a, 19, ind, 0),
            HintStatus::Rejected(ind, HintRejection::TimestampMismatch),
        ),
        (
            HintPolicy::QualifiedIndependent,
            hint(a, 20, ind, 20001),
            HintStatus::Rejected(ind, HintRejection::UncertaintyTooLarge),
        ),
        (
            HintPolicy::QualifiedIndependent,
            hint(a, 20, ind, u32::MAX),
            HintStatus::Rejected(ind, HintRejection::UncertaintyTooLarge),
        ),
        (
            HintPolicy::QualifiedBoth,
            AccelerationAid::Invalid(cmd),
            HintStatus::Rejected(cmd, HintRejection::DeclaredInvalid),
        ),
    ];
    for (policy, aid, expected) in cases {
        let result = FusionConfig::new(500_000, policy)
            .unwrap()
            .assess(p, &sample(f, [0; 3], 20, aid), 2404)
            .unwrap();
        assert_eq!(result.hint_status(), expected);
        assert_eq!(result.reference(), fallback.reference());
        assert_eq!(result.raw_score_q16(), fallback.raw_score_q16());
    }
    for (policy, src) in [
        (HintPolicy::QualifiedIndependent, ind),
        (HintPolicy::QualifiedCommandModel, cmd),
        (HintPolicy::QualifiedBoth, cmd),
    ] {
        let result = FusionConfig::new(500_000, policy)
            .unwrap()
            .assess(p, &sample(f, [0; 3], 20, hint(a, 20, src, 20000)), 2404)
            .unwrap();
        assert_eq!(result.hint_status(), HintStatus::Selected(src));
        assert_eq!(result.raw_score_q16(), 65536);
        assert_eq!(result.reference().unwrap().up(), p);
        assert_eq!(result.reference().unwrap().norm_ug(), 1_000_000);
    }
    // Selected hint that gives an unusable residual must not silently switch
    // to the uncompensated vector. Large corrected residual allowed to 40g.
    let zero = cfg()
        .assess(p, &sample(f, [0; 3], 20, hint(f, 20, ind, 0)), 2404)
        .unwrap();
    assert_eq!(zero.reference(), Err(AccelReferenceError::NormTooSmall));
    let large = cfg()
        .assess(
            p,
            &sample(
                [16_000_000; 3],
                [0; 3],
                20,
                hint([-20_000_000; 3], 20, ind, 0),
            ),
            2404,
        )
        .unwrap();
    assert_eq!(
        large.reference().unwrap().norm_ug(),
        (3.0_f64.sqrt() * 36_000_000.0).floor() as u32
    );
    assert_eq!(large.raw_score_q16(), 0);
}

#[test]
fn uncertainty_reduces_both_scores_conservatively() {
    let p = up([0, 0, 1_000_000]);
    let f = [105_000, 0, 1_065_000];
    let n = norm(f.map(f64::from));
    let chord = norm(sub(unit(f.map(f64::from)), [0., 0., 1.]));
    let full = 2.0 * (1.5_f64.to_radians()).sin();
    let zero = 2.0 * (6.0_f64.to_radians()).sin();
    let mut previous = (65536, 65536);
    for e in [0, 1, 5000, 10000, 20000] {
        let a = cfg()
            .assess(
                p,
                &sample(
                    f,
                    [0; 3],
                    0,
                    hint([0; 3], 0, AccelerationSource::IndependentlyObserved, e),
                ),
                2404,
            )
            .unwrap();
        let actual = (a.norm_score_q16(), a.innovation_score_q16());
        let oracle = (
            score((n - 1_000_000.).abs() + f64::from(e), 50_000., 150_000.),
            score(chord + 2. * f64::from(e) / n, full, zero),
        );
        assert!(actual.0 <= oracle.0 + 1 && actual.1 <= oracle.1 + 1);
        assert!(actual.0.abs_diff(oracle.0) <= 2 && actual.1.abs_diff(oracle.1) <= 1);
        assert!(actual.0 <= previous.0 && actual.1 <= previous.1);
        previous = actual;
    }
}

#[test]
fn ten_second_fusion_oracle_n6() {
    let full = 2.0 * (1.5_f64.to_radians()).sin();
    let zero = 2.0 * (6.0_f64.to_radians()).sin();
    for seed in [0_u64, 7, 42] {
        let mut state = up([12_000, -15_000, 1_000_000]);
        let mut truth = vec(state);
        let mut now = 0;
        let mut rnd = seed;
        let mut max_error = 0_f64;
        for i in 0..4160 {
            rnd = rnd.wrapping_mul(6364136223846793005).wrapping_add(1);
            let dt = 1500 + (rnd % 2001) as u32;
            now += u64::from(dt);
            let t = now as f64 / 1e6;
            // Deliberately varying reference including low-score intervals.
            let f = [
                (92_000. * (0.9 * t).sin()) as i32,
                (44_000. * (1.7 * t).cos()) as i32,
                1_000_000 + (130_000. * (0.45 * t).sin()) as i32,
            ];
            let rate = [
                (800. * t.sin()) as i32,
                (2000. * (0.9 * t).cos()) as i32,
                300,
            ];
            let s = sample(f, rate, now, AccelerationAid::Absent);
            let p = state.predict(s.angular_velocity, dt).unwrap();
            // Analytic Rodrigues rotation of independent previous state.
            let w = rate.map(|x| -(f64::from(x) / 1000.).to_radians());
            let m = norm(w);
            let axis = unit(w);
            let a = m * f64::from(dt) / 1e6;
            let cross = [
                axis[1] * truth[2] - axis[2] * truth[1],
                axis[2] * truth[0] - axis[0] * truth[2],
                axis[0] * truth[1] - axis[1] * truth[0],
            ];
            let dot = (0..3).map(|k| axis[k] * truth[k]).sum::<f64>();
            let pred = unit(core::array::from_fn(|k| {
                truth[k] * a.cos() + cross[k] * a.sin() + axis[k] * dot * (1. - a.cos())
            }));
            let f = f.map(f64::from);
            let ref_up = unit(f);
            let norm_score = score((norm(f).floor() - 1_000_000.).abs(), 50_000., 150_000.);
            let innovation = score(norm(sub(ref_up, pred)), full, zero);
            let raw = norm_score.min(innovation);
            let a = FusionConfig::default().assess(p, &s, dt).unwrap();
            assert!(a.norm_score_q16().abs_diff(norm_score) <= 1);
            assert!(
                a.innovation_score_q16().abs_diff(innovation) <= 1,
                "sample {i}"
            );
            let scheduled = if i % 17 == 0 { 1000 } else { 65536 };
            let eff = if raw < 32768 { 0 } else { raw.min(scheduled) };
            let weight = f64::from(dt) / (500_000. + f64::from(dt)) * f64::from(eff) / 65536.;
            truth = unit(core::array::from_fn(|k| {
                (1. - weight) * pred[k] + weight * ref_up[k]
            }));
            let result = a.correct(scheduled).unwrap();
            assert!(result.effective_score_q16.abs_diff(eff) <= 1);
            state = result.up;
            max_error = max_error.max(angle(vec(state), truth));
        }
        eprintln!("N6 seed {seed} max error {max_error:.9} deg");
        assert!(max_error <= 0.01);
    }
}

#[test]
fn coupled_cart_pendulum_prescribed_trajectory_d3_primitive() {
    use std::f64::consts::PI;
    let src = AccelerationSource::IndependentlyObserved;
    for l in [0.15, 0.25, 0.40] {
        for h in [0., 0.10, 0.25] {
            for amplitude in [-8_f64, 3., 8.] {
                for variable_dt in [false, true] {
                    let a = amplitude.to_radians();
                    let w = 2. * PI * 0.7;
                    // Identical trajectories with no hint, exact hint, bounded
                    // error hint, and invalid command-model estimate.
                    for variant in 0..4 {
                        let mut u = up([
                            (-a.sin() * 1e6).round() as i32,
                            0,
                            (a.cos() * 1e6).round() as i32,
                        ]);
                        let mut now = 0_u64;
                        let mut seed = 42_u64;
                        let mut sum = 0.;
                        let mut peak = 0_f64;
                        let mut count = 0;
                        let mut rejected = 0;
                        while now < 10_000_000 {
                            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                            let dt = if variable_dt {
                                1500 + (seed % 2001) as u32
                            } else {
                                2404
                            };
                            now += u64::from(dt);
                            let t = now as f64 / 1e6;
                            let theta = a * (w * t).cos();
                            let rate = -a * w * (w * t).sin();
                            let dd = -w * w * theta;
                            let g = 9.80665;
                            let xdd = (g * theta.sin() - l * dd) / theta.cos();
                            let ax = xdd + h * theta.cos() * dd - h * theta.sin() * rate * rate;
                            let az = -h * theta.sin() * dd - h * theta.cos() * rate * rate;
                            // Independent world-to-body rotation at the IMU point.
                            let ab = [
                                (theta.cos() * ax - theta.sin() * az) / g,
                                0.,
                                (theta.sin() * ax + theta.cos() * az) / g,
                            ];
                            let f = [ab[0] - theta.sin(), 0., ab[2] + theta.cos()]
                                .map(|x| (x * 1e6).round() as i32);
                            let quant = ab.map(|x| (x * 1e6).round() as i32);
                            let aid = match variant {
                                0 => AccelerationAid::Absent,
                                1 => hint(quant, now, src, 0),
                                2 => {
                                    hint([quant[0] + 5000, -5000, quant[2] - 5000], now, src, 20000)
                                }
                                _ => hint(
                                    [quant[0] + 150000, 0, quant[2]],
                                    now,
                                    AccelerationSource::CommandModel,
                                    20000,
                                ),
                            };
                            let s = sample(
                                f,
                                [0, (rate.to_degrees() * 1000.).round() as i32, 0],
                                now,
                                aid,
                            );
                            let pred = u.predict(s.angular_velocity, dt).unwrap();
                            let assessed = cfg().assess(pred, &s, dt).unwrap();
                            if variant == 3 {
                                assert_eq!(
                                    assessed.hint_status(),
                                    HintStatus::Rejected(
                                        AccelerationSource::CommandModel,
                                        HintRejection::SourceNotEnabled
                                    )
                                );
                            }
                            if assessed.raw_score_q16() < 32768 {
                                rejected += 1;
                            }
                            u = assessed.correct(65536).unwrap().up;
                            let err = (f64::from(u.pitch_mdeg().unwrap()) / 1000.
                                - theta.to_degrees())
                            .abs();
                            sum += err * err;
                            peak = peak.max(err);
                            count += 1;
                        }
                        let rms = (sum / f64::from(count)).sqrt();
                        if variant == 1 {
                            assert!(rms <= 0.4 && peak <= 1. && rejected == 0);
                        }
                        if variant == 2 {
                            assert!(rms <= 1.5 && peak <= 2.5 && rejected == 0);
                        }
                        eprintln!("D3 primitive l={l} h={h} amplitude={amplitude} jitter={variable_dt} variant={variant}: rms={rms:.4} peak={peak:.4} rejected={rejected}/{count}");
                    }
                }
            }
        }
    }
}
