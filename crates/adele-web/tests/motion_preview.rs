use adele_web::motion_preview::{ConditionalMotion, MotionObservation, MotionPreview, Unavailable};
use serde_json::{json, Value};
use std::f64::consts::TAU;
use std::num::NonZeroU64;

fn preview() -> MotionPreview {
    MotionPreview::new([NonZeroU64::new(10_000).unwrap(); 2])
}

fn frame(seq: u64, time: u64, counts: [i64; 2], pitch: i64) -> Value {
    let theta = (pitch as f64 / 1000.0).to_radians();
    let q = (1_u64 << 30) as f64;
    let side = |n| json!({"emitted_steps":n,"radius_um":45000,"steps_per_revolution":3600});
    json!({
        "version":1,"stream_id":"test","sequence":seq,"time_us":time,
        "source_kind":"simulated","run_state":"running","end_reason":null,
        "operation":{"state":"armed","stop_reason":null},
        "attitude":{"state":"valid","fault":null,"sample_time_us":time,
            "up_q30":[(-theta.sin()*q).round() as i64,0,(theta.cos()*q).round() as i64],
            "upright_hemisphere":true,"pitch_mdeg":pitch,"pitch_rate_mdeg_s":0,
            "corrected_gyro_mdeg_s":[0,0,0],"raw_score_q16":65536,
            "effective_score_q16":65536,"reference_ready":true,"gyro_only_budget_available":false},
        "acquisition":null,"wheels":{"sample_time_us":time,
            "left":side(counts[0]),"right":side(counts[1]),"track_width_um":227000}
    })
}
fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} != {b}");
}
fn conditional(o: MotionObservation) -> ConditionalMotion {
    match o {
        MotionObservation::Conditional(m) => m,
        other => panic!("{other:?}"),
    }
}
fn baseline(p: &mut MotionPreview, f: &Value) {
    assert_eq!(
        p.observe(f),
        MotionObservation::Baseline {
            sample_us: f["time_us"].as_u64().unwrap()
        }
    );
}

#[test]
fn signed_exact_deltas_and_reverse() {
    let mut p = preview();
    let n = 9_007_199_254_740_990;
    baseline(&mut p, &frame(0, 100_000, [n, -n], 0));
    let m = conditional(p.observe(&frame(1, 150_000, [n + 1, -n + 1], 0)));
    let step = 0.045 * TAU / 3600.0;
    near(m.left_arc_m, step);
    near(m.right_arc_m, step);
    near(m.forward_m_s, step / 0.05);
    near(m.x_m, step);
    near(m.y_m, 0.0);
    near(m.wheel_yaw_rad_s, 0.0);
    let m = conditional(p.observe(&frame(2, 200_000, [n, -n], 0)));
    near(m.x_m, 0.0);
    near(m.forward_m_s, -step / 0.05);
    assert_eq!(m.origin_sample_us, 100_000);
}

#[test]
fn tilt_corrects_relative_rotation_and_turn_uses_configured_geometry() {
    let mut p = preview();
    baseline(&mut p, &frame(0, 100_000, [0, 0], 0));
    let m = conditional(p.observe(&frame(1, 150_000, [-100, -100], 10000)));
    near(m.x_m, 0.0);
    let m = conditional(p.observe(&frame(2, 200_000, [-100, -100], 15000)));
    near(m.x_m, 0.045 * 5_f64.to_radians());
    let mut p = preview();
    let mut a = frame(0, 100_000, [0, 0], 0);
    a["wheels"]["right"]["radius_um"] = json!(50000);
    a["attitude"]["corrected_gyro_mdeg_s"] = json!([0, 0, 10000]);
    baseline(&mut p, &a);
    let mut b = frame(1, 200_000, [100, 200], 0);
    b["wheels"]["right"]["radius_um"] = json!(50000);
    b["attitude"]["corrected_gyro_mdeg_s"] = json!([0, 0, 10000]);
    let m = conditional(p.observe(&b));
    let l = TAU * 100.0 / 3600.0 * 0.045;
    let r = TAU * 200.0 / 3600.0 * 0.05;
    let yaw = (r - l) / 0.227;
    let d = (r + l) / 2.0;
    near(m.wheel_yaw_rad_s, yaw / 0.1);
    near(m.gyro_up_rad_s, 10_f64.to_radians());
    near(m.yaw_disagreement_rad_s, yaw / 0.1 - 10_f64.to_radians());
    near(m.x_m, d * yaw.sin() / yaw);
    near(m.y_m, d * (1.0 - yaw.cos()) / yaw);
    near(m.relative_heading_rad, yaw);
}

#[test]
fn loss_and_repetition_never_bridge_segments() {
    let mut p = preview();
    baseline(&mut p, &frame(0, 100_000, [0, 0], 0));
    assert_eq!(
        p.observe(&frame(1, 100_000, [0, 0], 0)),
        MotionObservation::NoNewSample
    );
    assert_eq!(
        p.observe(&frame(2, 100_000, [1, 0], 0)),
        MotionObservation::Unavailable(Unavailable::ChangedRepeatedSample)
    );
    baseline(&mut p, &frame(3, 150_000, [20, 20], 0));
    assert_eq!(
        p.observe(&frame(4, 250_001, [30, 30], 0)),
        MotionObservation::Unavailable(Unavailable::Gap)
    );
    baseline(&mut p, &frame(5, 300_000, [40, 40], 0));
    let mut f = frame(6, 350_000, [50, 50], 0);
    f["wheels"] = Value::Null;
    assert_eq!(
        p.observe(&f),
        MotionObservation::Unavailable(Unavailable::WheelsUnavailable)
    );
    baseline(&mut p, &frame(7, 400_000, [80, 80], 0));
    let m = conditional(p.observe(&frame(8, 450_000, [81, 81], 0)));
    near(m.x_m, 0.045 * TAU / 3600.0);
    assert_eq!(m.origin_sample_us, 400_000);
    let mut f = frame(9, 500_000, [100, 100], 0);
    f["wheels"]["track_width_um"] = json!(250000);
    assert_eq!(
        p.observe(&f),
        MotionObservation::Unavailable(Unavailable::WheelsUnavailable)
    );
    assert_eq!(
        p.observe(&frame(10, 550_000, [100, 100], 0)),
        MotionObservation::Unavailable(Unavailable::WheelsUnavailable)
    );
    let mut f = frame(0, 10, [0, 0], 0);
    f["stream_id"] = json!("new");
    baseline(&mut p, &f);
}

#[test]
fn unsupported_conditions_are_explicit() {
    let check = |f: Value, reason| {
        assert_eq!(
            preview().observe(&f),
            MotionObservation::Unavailable(reason)
        )
    };
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["time_us"] = json!(107001);
    check(f, Unavailable::Stale);
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["wheels"]["sample_time_us"] = json!(98999);
    check(f, Unavailable::NotCoincident);
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["operation"] = json!({"state":"inhibited","stop_reason":"watchdog"});
    check(f, Unavailable::Inhibited);
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["attitude"]["reference_ready"] = json!(false);
    check(f, Unavailable::AttitudeUnavailable);
    check(frame(0, 100_000, [0, 0], 31000), Unavailable::NonPlanar);
    let mut p = preview();
    let mut a = frame(0, 100_000, [0, 0], 0);
    a["wheels"]["track_width_um"] = json!(1000);
    baseline(&mut p, &a);
    let mut b = frame(1, 150_000, [0, 100], 0);
    b["wheels"]["track_width_um"] = json!(1000);
    assert_eq!(
        p.observe(&b),
        MotionObservation::Unavailable(Unavailable::OutsideDomain)
    );
}

#[test]
fn source_kind_has_no_effect_on_estimate() {
    let results = ["simulated", "real", "replay"].map(|kind| {
        let mut p = preview();
        let mut a = frame(0, 100_000, [0, 0], 0);
        let mut b = frame(1, 150_000, [5, 6], 0);
        a["source_kind"] = json!(kind);
        b["source_kind"] = json!(kind);
        baseline(&mut p, &a);
        conditional(p.observe(&b))
    });
    assert_eq!(results[0], results[1]);
    assert_eq!(results[0], results[2]);
}

#[test]
fn disarmed_unknown_and_paused_clear_motion_segment() {
    for (field, value, reason) in [
        (
            "operation",
            json!({"state":"disarmed","stop_reason":null}),
            Unavailable::NotArmed,
        ),
        (
            "operation",
            json!({"state":"unknown","stop_reason":null}),
            Unavailable::NotArmed,
        ),
        ("run_state", json!("paused"), Unavailable::NotRunning),
        (
            "operation",
            json!({"state":"inhibited","stop_reason":"watchdog"}),
            Unavailable::Inhibited,
        ),
    ] {
        let mut p = preview();
        baseline(&mut p, &frame(0, 100_000, [0, 0], 0));
        conditional(p.observe(&frame(1, 150_000, [10, 10], 0)));
        let mut stopped = frame(2, 200_000, [20, 20], 0);
        stopped[field] = value;
        assert_eq!(p.observe(&stopped), MotionObservation::Unavailable(reason));
        baseline(&mut p, &frame(3, 250_000, [300, 300], 0));
        let m = conditional(p.observe(&frame(4, 300_000, [301, 301], 0)));
        near(m.x_m, 0.045 * TAU / 3600.0);
        assert_eq!(m.origin_sample_us, 250_000);
    }
}

#[test]
fn step_rate_bound_independent_per_side_and_direction() {
    for side in 0..2 {
        for sign in [-1, 1] {
            for dt in [50_u64, 100, 101, 50_000] {
                let rates = [10_000_u64, 20_000];
                let limit = (rates[side] * (dt + 1)).div_ceil(1_000_000) as i64;
                for extra in [0, 1] {
                    let mut p = MotionPreview::new(rates.map(|r| NonZeroU64::new(r).unwrap()));
                    baseline(&mut p, &frame(0, 100_000, [0, 0], 0));
                    let mut counts = [0, 0];
                    counts[side] = sign * (limit + extra);
                    let got = p.observe(&frame(1, 100_000 + dt, counts, 0));
                    if extra == 0 {
                        conditional(got);
                    } else {
                        assert_eq!(
                            got,
                            MotionObservation::Unavailable(Unavailable::StepRateExceeded)
                        );
                        baseline(&mut p, &frame(2, 200_000, counts, 0));
                        let m = conditional(p.observe(&frame(3, 250_000, counts, 0)));
                        near(m.x_m, 0.0);
                    }
                }
            }
        }
    }
}

#[test]
fn simultaneous_counter_reset_and_extreme_jump_are_rejected() {
    for initial in [
        [125_000, 125_000],
        [-125_000, -125_000],
        [9_007_199_254_740_991, -9_007_199_254_740_991],
    ] {
        let mut p = preview();
        baseline(&mut p, &frame(0, 100_000, initial, 0));
        assert_eq!(
            p.observe(&frame(1, 150_000, [0, 0], 0)),
            MotionObservation::Unavailable(Unavailable::StepRateExceeded)
        );
        baseline(&mut p, &frame(2, 200_000, [0, 0], 0));
        let m = conditional(p.observe(&frame(3, 250_000, [1, 1], 0)));
        near(m.x_m, 0.045 * TAU / 3600.0);
    }
}

#[test]
fn roll_and_inversion_reject_only_outside_domain() {
    let q = (1_u64 << 30) as f64;
    for (angle, usable) in [
        (0.99_f64, true),
        (-0.99, true),
        (1.01, false),
        (-1.01, false),
        (180.0, false),
    ] {
        let mut f = frame(0, 100_000, [0, 0], 0);
        let a = angle.to_radians();
        f["attitude"]["up_q30"] = json!([
            0,
            (q * a.sin()).round() as i64,
            (q * a.cos()).round() as i64
        ]);
        f["attitude"]["upright_hemisphere"] = json!(a.cos() > 0.0);
        let mut p = preview();
        if usable {
            baseline(&mut p, &f);
        } else {
            assert_eq!(
                p.observe(&f),
                MotionObservation::Unavailable(Unavailable::NonPlanar)
            );
        }
    }
}

#[test]
fn heading_accumulates_across_full_turns_with_both_signs() {
    for sign in [-1, 1] {
        let mut p = preview();
        baseline(&mut p, &frame(0, 100_000, [0, 0], 0));
        let mut result = None;
        for i in 1..=240_i64 {
            let counts = [-sign * i * 500, sign * i * 500];
            result = Some(conditional(p.observe(&frame(
                i as u64,
                100_000 + i as u64 * 50_000,
                counts,
                0,
            ))));
        }
        let m = result.unwrap();
        near(
            m.relative_heading_rad,
            sign as f64 * 240.0 * (2.0 * 500.0 * TAU * 0.045 / 3600.0 / 0.227),
        );
        assert!(m.relative_heading_rad.abs() > TAU);
        near(m.x_m, 0.0);
        near(m.y_m, 0.0);
    }
}

#[test]
fn v2_retains_committed_pair_until_both_members_advance() {
    use adele_web::motion::{compose, validate, MotionProducer};
    let mut p = MotionProducer::new(Some([NonZeroU64::new(15_000).unwrap(); 2])).unwrap();
    let mut f = frame(0, 100_200, [0, 0], 0);
    f["attitude"]["sample_time_us"] = json!(100_000);
    let first = p.observe(&f).unwrap();
    assert_eq!(first["status"], "baseline");
    assert_eq!(first["segment_id"], 0);
    validate(&compose(f.clone(), first.clone())).unwrap();
    f["sequence"] = json!(1);
    f["time_us"] = json!(102_404);
    f["attitude"]["sample_time_us"] = json!(102_404);
    assert_eq!(p.observe(&f).unwrap(), first);
    f["sequence"] = json!(2);
    f["time_us"] = json!(102_604);
    f["wheels"]["sample_time_us"] = json!(102_604);
    f["wheels"]["left"]["emitted_steps"] = json!(5);
    f["wheels"]["right"]["emitted_steps"] = json!(30);
    let committed = p.observe(&f).unwrap();
    assert_eq!(committed["status"], "conditional");
    assert_eq!(committed["sample_attitude_us"], 102_404);
    assert_eq!(committed["sample_wheel_us"], 102_604);
    assert_ne!(committed["y_um"], 0);
    for now in [109_404, 109_405, 202_404] {
        f["sequence"] = json!(f["sequence"].as_u64().unwrap() + 1);
        f["time_us"] = json!(now);
        assert_eq!(p.observe(&f).unwrap(), committed);
        validate(&compose(f.clone(), committed.clone())).unwrap();
    }
    f["sequence"] = json!(6);
    f["time_us"] = json!(202_405);
    let stopped = p.observe(&f).unwrap();
    assert_eq!(stopped["reason"], "gap");
    assert!(stopped["segment_id"].is_null());
    let f = frame(7, 205_000, [20, 40], 0);
    let next = p.observe(&f).unwrap();
    assert_eq!(next["status"], "baseline");
    assert_eq!(next["segment_id"], 1);
    let m = p.observe(&frame(8, 210_000, [21, 41], 0)).unwrap();
    assert_eq!(m["y_um"], 0);
    assert_eq!(m["relative_heading_mdeg"], 0);
    let mut f = frame(0, 100, [0, 0], 0);
    f["stream_id"] = json!("next_epoch");
    assert_eq!(p.observe(&f).unwrap()["segment_id"], 0);
}

#[test]
fn v2_pair_skew_boundary_and_schema() {
    use adele_web::motion::{compose, validate, MotionProducer};
    for skew in [1000, 1001] {
        let mut p = MotionProducer::new(Some([NonZeroU64::new(15_000).unwrap(); 2])).unwrap();
        let mut f = frame(0, 100_000 + skew, [0, 0], 0);
        f["attitude"]["sample_time_us"] = json!(100_000);
        let m = p.observe(&f).unwrap();
        if skew == 1000 {
            assert_eq!(m["status"], "baseline");
        } else {
            assert_eq!(m["reason"], "skew_exceeded");
        }
        let mut wire = compose(f, m);
        validate(&wire).unwrap();
        wire["motion"]["truth"] = json!(0);
        assert!(validate(&wire).is_err());
    }
}

#[test]
fn rolling_rate_window_uses_actual_pairs_without_changing_position() {
    // At roughly 416 Hz a single step must not become a 2.4 ms speed spike.
    // Irregular timestamps distinguish a real source window from averaging
    // a fixed number of observations or dividing by a nominal period.
    let mut p = preview();
    let t0 = 100_000;
    baseline(&mut p, &frame(0, t0, [0, 0], 0));
    let times = [
        2_400, 4_800, 7_200, 9_600, 12_000, 14_400, 16_800, 19_300, 21_900,
    ];
    let step = 0.045 * TAU / 3600.0;
    for (i, &t) in times.iter().enumerate() {
        let n = if t >= 16_800 { 1 } else { 0 };
        let m = conditional(p.observe(&frame(i as u64 + 1, t0 + t, [n, n], 0)));
        let start = if t >= 21_900 {
            4_800
        } else if t >= 19_300 {
            2_400
        } else {
            0
        };
        assert_eq!(m.rate_start_us, t0 + start);
        assert_eq!(m.rate_start_attitude_us, t0 + start);
        near(m.forward_m_s, n as f64 * step / ((t - start) as f64 * 1e-6));
        near(m.x_m, n as f64 * step);
        near(m.left_arc_m, if t == 16_800 { step } else { 0.0 });
    }
    let mut f = frame(10, 130_000, [1, 1], 0);
    f["operation"] = json!({"state":"inhibited","stop_reason":"watchdog"});
    assert_eq!(
        p.observe(&f),
        MotionObservation::Unavailable(Unavailable::Inhibited)
    );
    baseline(&mut p, &frame(11, 132_000, [50, 50], 0));
    let m = conditional(p.observe(&frame(12, 134_000, [51, 51], 0)));
    assert_eq!(m.rate_start_us, 132_000);
    near(m.forward_m_s, step / 0.002);
    near(m.x_m, step);
}

#[test]
fn rate_window_asymmetric_arcs_gyro_projection_and_published_units() {
    use adele_web::motion::{compose, validate, MotionProducer};
    let mut p = MotionProducer::new(Some([NonZeroU64::new(15_000).unwrap(); 2])).unwrap();
    let t = 100_000;
    let mut f = frame(0, t, [0, 0], 15000);
    f["wheels"]["right"]["steps_per_revolution"] = json!(1800);
    f["attitude"]["corrected_gyro_mdeg_s"] = json!([10000, 0, 20000]);
    p.observe(&f).unwrap();
    let mut previous = f.clone();
    let mut m = Value::Null;
    for i in 1..=8 {
        f = frame(i, t + i * 2400, [i as i64, 0], 15000);
        f["wheels"]["right"]["steps_per_revolution"] = json!(1800);
        f["attitude"]["corrected_gyro_mdeg_s"] = json!([10000, 0, 20000 + i * 1000]);
        m = p.observe(&f).unwrap();
        validate(&compose(f.clone(), m.clone())).unwrap();
        if i == 1 {
            previous = f.clone();
        }
    }
    // At 19.2 ms the newest older-than-window pair is at 2.4 ms.
    assert_eq!(m["rate_start_wheel_us"], 102400);
    let arc = 0.045 * TAU * 7.0 / 3600.0;
    let yaw = -arc / 0.227;
    assert_eq!(
        m["wheel_yaw_mdeg_s"],
        (yaw.to_degrees() / 0.0168 * 1000.0).round() as i64
    );
    let gyro = |f: &Value| -> f64 {
        let up = &f["attitude"]["up_q30"];
        let g = &f["attitude"]["corrected_gyro_mdeg_s"];
        (0..3)
            .map(|i| {
                up[i].as_i64().unwrap() as f64 * g[i].as_i64().unwrap() as f64
                    / (1_u64 << 30) as f64
            })
            .sum()
    };
    assert_eq!(
        m["gyro_up_mdeg_s"],
        ((gyro(&previous) + gyro(&f)) / 2.0).round() as i64
    );
    let heading = -(0.045 * TAU * 8.0 / 3600.0) / 0.227;
    assert_eq!(
        m["relative_heading_mdeg"],
        (heading.to_degrees() * 1000.0).round() as i64
    );
    let mut bad = m.clone();
    bad["rate_start_wheel_us"] = json!(119000);
    assert!(validate(&compose(f.clone(), bad)).is_err());
    let mut bad = m.clone();
    bad.as_object_mut()
        .unwrap()
        .remove("rate_start_attitude_us");
    assert!(validate(&compose(f, bad)).is_err());
}
