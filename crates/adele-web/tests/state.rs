use adele_web::state::{decode, project, Ingress, OptionalStatus};
use adele_web::transport::Hub;
use balance_sim::closed_loop::{trial, Fixture};
use serde_json::{json, Value};
use std::sync::{Arc, Mutex};

fn example() -> Value {
    let doc = include_str!("../../../docs/gui-design.md");
    let raw = doc
        .split("```json\n")
        .nth(1)
        .unwrap()
        .split("```")
        .next()
        .unwrap();
    serde_json::from_str(raw).unwrap()
}

#[test]
fn lexical_gate_and_schema() {
    let frame = example();
    let raw = frame.to_string();
    assert_eq!(decode(&raw), Ok(frame));
    for token in ["1.0", "1e0", "-0", "9007199254740991.4", "9007199254740992"] {
        let changed = raw.replace("\"version\":1", &format!("\"version\":{token}"));
        assert!(decode(&changed).is_err(), "{token}");
    }
    let duplicate = raw.replacen('{', "{\"version\":1,", 1);
    assert!(decode(&duplicate).is_err());
    let escaped = raw.replacen('{', "{\"versio\\u006e\":1,", 1);
    assert!(decode(&escaped).is_err());
}

#[test]
fn late_optional_block_preserves_core_fault() {
    let mut ingress = Ingress::default();
    let mut frame = example();
    frame["acquisition"] = json!({
        "sample_time_us":461538,
        "specific_force_ug":{"status":"available","value":[0,0,1000000]},
        "angular_velocity_mdeg_s":{"status":"available","value":[0,0,0]}
    });
    ingress.accept(&frame).unwrap();
    frame["sequence"] = json!(1);
    frame["attitude"]["state"] = json!("invalid");
    frame["attitude"]["fault"] = json!("clock_regression");
    frame["attitude"]["reference_ready"] = json!(false);
    frame["operation"] = json!({"state":"inhibited","stop_reason":"estimator_fault"});
    frame["acquisition"]["sample_time_us"] = json!(454326);
    assert_eq!(
        ingress.accept(&frame).unwrap().0,
        OptionalStatus::OutOfSequence
    );
    frame["sequence"] = json!(2);
    frame["acquisition"] = Value::Null;
    assert_eq!(ingress.accept(&frame).unwrap().0, OptionalStatus::Absent);
    frame["sequence"] = json!(3);
    frame["acquisition"] = json!({
        "sample_time_us":454326,
        "specific_force_ug":{"status":"missing","value":null},
        "angular_velocity_mdeg_s":{"status":"missing","value":null}
    });
    assert_eq!(
        ingress.accept(&frame).unwrap().0,
        OptionalStatus::OutOfSequence
    );
    assert!(ingress.accept(&frame).is_err());
}

#[test]
fn ordered_distribution_and_slow_receiver() {
    let hub = Hub::default();
    let mut receiver = hub.subscribe();
    let mut slow = hub.subscribe();
    let mut frame = example();
    for seq in 0..64 {
        frame["sequence"] = json!(seq);
        frame["time_us"] = json!(1_000_000 + seq * 100);
        if seq == 5 {
            frame["operation"] = json!({"state":"inhibited","stop_reason":"watchdog"});
        }
        hub.publish(frame.clone()).unwrap();
        let got = receiver.try_recv().unwrap();
        assert_eq!(got.frame, frame);
    }
    assert!(matches!(
        slow.try_recv(),
        Err(tokio::sync::broadcast::error::TryRecvError::Lagged(_))
    ));
}

#[test]
fn observation_is_passive_and_projects_real_estimator() {
    for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
        let frames = Arc::new(Mutex::new(Vec::new()));
        let target = frames.clone();
        trial::run_observed(
            fixture,
            1500,
            1,
            20_000_000,
            Box::new(move |sample| target.lock().unwrap().push(sample)),
        )
        .unwrap();
        let mut ingress = Ingress::default();
        for (seq, sample) in frames.lock().unwrap().iter().enumerate() {
            let mut frame = project(*sample);
            frame["sequence"] = json!(seq);
            ingress.accept(&frame).unwrap();
        }
        assert!(frames.lock().unwrap().last().unwrap().ended);
    }
}
