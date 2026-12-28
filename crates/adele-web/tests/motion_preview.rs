use adele_web::motion_preview::{ConditionalMotion, MotionObservation, MotionPreview, Unavailable};
use serde_json::{json, Value};
use std::f64::consts::TAU;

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
    let mut p = MotionPreview::default();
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
    let mut p = MotionPreview::default();
    baseline(&mut p, &frame(0, 100_000, [0, 0], 0));
    let m = conditional(p.observe(&frame(1, 150_000, [-100, -100], 10000)));
    near(m.x_m, 0.0);
    let m = conditional(p.observe(&frame(2, 200_000, [-100, -100], 15000)));
    near(m.x_m, 0.045 * 5_f64.to_radians());
    let mut p = MotionPreview::default();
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
    let mut p = MotionPreview::default();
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
            MotionPreview::default().observe(&f),
            MotionObservation::Unavailable(reason)
        )
    };
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["time_us"] = json!(107001);
    check(f, Unavailable::Stale);
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["wheels"]["sample_time_us"] = json!(99999);
    check(f, Unavailable::NotCoincident);
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["operation"] = json!({"state":"inhibited","stop_reason":"watchdog"});
    check(f, Unavailable::Inhibited);
    let mut f = frame(0, 100_000, [0, 0], 0);
    f["attitude"]["reference_ready"] = json!(false);
    check(f, Unavailable::AttitudeUnavailable);
    check(frame(0, 100_000, [0, 0], 31000), Unavailable::NonPlanar);
    let mut p = MotionPreview::default();
    baseline(&mut p, &frame(0, 100_000, [0, 0], 0));
    assert_eq!(
        p.observe(&frame(1, 150_000, [0, 100000], 0)),
        MotionObservation::Unavailable(Unavailable::OutsideDomain)
    );
}

#[test]
fn source_kind_has_no_effect_on_estimate() {
    let results = ["simulated", "real", "replay"].map(|kind| {
        let mut p = MotionPreview::default();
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
