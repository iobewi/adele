use balance_control::Gain;
use balance_sim::closed_loop::{
    diagnostic_angles_mdeg, mechanics, motor, schedule, Fixture, Gains, FREQUENCY_HZ,
    TRAINING_ANGLES_MDEG, VALIDATION_ANGLES_MDEG,
};
use std::collections::BTreeSet;

#[test]
fn sim07_scenario_partitions_are_disjoint() {
    let mut angles = BTreeSet::new();
    for angle in TRAINING_ANGLES_MDEG
        .into_iter()
        .chain(VALIDATION_ANGLES_MDEG)
        .chain(diagnostic_angles_mdeg())
    {
        assert!(angles.insert(angle));
    }
    assert_eq!(angles.len(), 54);
}

#[test]
fn sim07_manifest_and_real_adapter() {
    let calendar = schedule(1);
    assert_eq!(calendar.hz, FREQUENCY_HZ);
    let (at, latency) = calendar.at(416).unwrap();
    assert_eq!(at, 1_000_000_000);
    assert_eq!(latency.delivery_ns, 0);
    assert_eq!(latency.completion_ns, 109_000);
    assert_eq!(latency.transport_ns, 0);
    let model = mechanics().unwrap();
    assert_eq!(model.parameters().wheel_radius_m.value, 0.05);
    let ideal = motor(Fixture::IdealF1).unwrap();
    let dynamic = motor(Fixture::DynamicF6).unwrap();
    assert_eq!(ideal.parameters().field_damping_nm_s_rad.value, 0.0);
    assert_eq!(dynamic.parameters().field_damping_nm_s_rad.value, 0.05);
    let gains = Gains {
        kp: Gain::new(1, 10),
        ki: Gain::new(1, 10),
        kd: Gain::new(1, 100),
    };
    assert!(gains.is_pid());
    assert!(gains.adapter().unwrap().demand().is_none());
    assert!(!Gains {
        ki: Gain::new(0, 1),
        ..gains
    }
    .is_pid());
}

#[test]
fn sim07_upright_nominal_is_deterministic() {
    use balance_sim::closed_loop::trial::{run, Stop};
    let gains = Gains {
        kp: Gain::new(1, 10),
        ki: Gain::new(1, 10),
        kd: Gain::new(1, 100),
    };
    for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
        let first = run(fixture, gains, 0, 7, 10_000_000).unwrap();
        let second = run(fixture, gains, 0, 7, 10_000_000).unwrap();
        assert_eq!(first, second);
        assert_eq!(first.stop, Stop::Horizon);
        assert_eq!(first.duration_ns, 10_000_000);
        assert!(first.arm_ns < first.release_ns);
        assert_eq!(first.peak_pitch_deg, 0.0);
        assert!(first.applied_samples > 0);
    }
}

#[test]
fn sim07_signed_training_releases_use_production_feedback() {
    use balance_sim::closed_loop::trial::{run, Stop};
    use balance_sim::control_adapter::Event;
    for (fixture, kp) in [(Fixture::IdealF1, 1_000_000), (Fixture::DynamicF6, 500_000)] {
        let gains = Gains {
            kp: Gain::new(kp, 1_000_000),
            ki: Gain::new(8_000_000, 1_000_000),
            kd: Gain::new(10_000, 1_000_000),
        };
        let positive = run(fixture, gains, 2000, 1, 500_000_000).unwrap();
        let negative = run(fixture, gains, -2000, 1, 500_000_000).unwrap();
        assert_eq!(positive.stop, Stop::Horizon);
        assert_eq!(negative.stop, Stop::Horizon);
        assert!(positive.final_state.pitch_rad.abs() < 1_f64.to_radians());
        assert!(negative.final_state.pitch_rad.abs() < 1_f64.to_radians());
        assert!((positive.final_state.pitch_rad + negative.final_state.pitch_rad).abs() < 1e-8);
        assert!(positive.slew_bound_ns > 0);
        assert!(positive.slew_bound_ns <= positive.duration_ns);
        let first =
            positive
                .trace
                .iter()
                .flat_map(|row| &row.events)
                .find_map(|event| match event {
                    Event::Applied(command) if command.left_steps_s != 0 => {
                        Some(command.left_steps_s)
                    }
                    _ => None,
                });
        assert!(first.is_some_and(|rate| rate > 0));
    }
}
