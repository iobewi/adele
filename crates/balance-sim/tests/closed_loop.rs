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
        let settled = positive.settling_ns.unwrap();
        // Historical 2-degree training releases settle at about 109/111 ms.
        assert!((100_000_000..130_000_000).contains(&settled));
        assert_eq!(positive.saturated_samples, 0);
        assert_eq!(positive.speed_bound_ns, 0);
        assert_eq!(positive.torque_bound_ns, 0);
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

#[test]
fn sim07_pd_stops_keep_prefix_and_metrics() {
    use balance_sim::closed_loop::trial::{run, Stop};
    use balance_sim::control_adapter::Event;

    // Historical training-only negative controls, never reserved angles.
    for (fixture, kp, kd) in [
        (Fixture::IdealF1, 1_000_000, 10_000),
        (Fixture::DynamicF6, 1_000_000, 10_000),
        (Fixture::DynamicF6, 250_000, 50_000),
    ] {
        let gains = Gains {
            kp: Gain::new(kp, 1_000_000),
            ki: Gain::new(0, 1),
            kd: Gain::new(kd, 1_000_000),
        };
        let trial = run(fixture, gains, 2000, 1, 3_000_000_000).unwrap();
        match (fixture, kp) {
            (Fixture::IdealF1, _) => {
                assert_eq!(trial.stop, Stop::InfeasibleTorque);
                assert!((2_369_000_000..2_370_000_000).contains(&trial.duration_ns));
                assert!(trial.peak_pitch_deg > 10.0);
                assert!(trial.rms_after_two_s_deg.is_some());
            }
            (Fixture::DynamicF6, 1_000_000) => {
                assert_eq!(trial.stop, Stop::Slip);
                assert_eq!(trial.duration_ns, 2_324_991_990);
                assert!((trial.peak_pitch_deg - 16.497622849733972).abs() < 1e-6);
                assert!((trial.peak_after_two_s_deg - 16.497622849733972).abs() < 1e-6);
                assert!((trial.rms_after_two_s_deg.unwrap() - 12.037365962727726).abs() < 1e-6);
                assert!((trial.effort_steps2_s - 32_118_341.94468527).abs() < 0.1);
                assert!((trial.peak_displacement_m - 0.583119364457819).abs() < 1e-6);
                assert!((trial.peak_velocity_m_s - 0.9044570781006237).abs() < 1e-6);
                // Independent 2-us reference: 49.70 ms. R1 counted 54.15 ms.
                assert!((49_000_000..50_500_000).contains(&trial.torque_bound_ns));
            }
            (Fixture::DynamicF6, _) => {
                assert!(matches!(trial.stop, Stop::Control(_)));
                assert_eq!(trial.duration_ns, 302_855_615);
                assert!(trial.rms_after_two_s_deg.is_none());
            }
        }
        assert_eq!(trial.settling_ns, None);
        assert!(trial.duration_ns > 0);
        assert!(trial.effort_steps2_s > 0.0);
        assert!(trial.applied_samples > 0);
        assert!(trial.peak_displacement_m > 0.0);
        assert!(trial.peak_velocity_m_s > 0.0);
        let last = trial.trace.last().unwrap();
        assert_eq!(last.time_ns, trial.duration_ns);
        assert_eq!(last.truth, trial.final_state);
        assert_eq!(last.applied_steps_s, None);
        assert_eq!(last.executed_steps_s, 0.0);
        assert!(last.events.iter().any(|e| matches!(e, Event::Inhibited(_))));
    }
}

#[test]
fn sim07_saturation_and_speed_occupancy_match_trace() {
    use balance_sim::closed_loop::trial::{run, Stop};
    use balance_sim::control_adapter::Event;

    // Deliberately excessive gain for a short training-only regression.
    // Not a candidate gain and never used by search or validation.
    let gains = Gains {
        kp: Gain::new(100, 1),
        ki: Gain::new(8, 1),
        kd: Gain::new(1, 100),
    };
    let trial = run(Fixture::DynamicF6, gains, 2000, 1, 20_000_000).unwrap();
    assert_eq!(trial.stop, Stop::Horizon);
    assert_eq!(trial.duration_ns, 20_000_000);
    let mut previous = 0;
    let mut demand = 0_i32;
    let mut speed_ns = 0;
    let mut saturated = 0;
    let mut applied = 0;
    for row in &trial.trace {
        if demand.unsigned_abs() == 15_000 {
            speed_ns += row.time_ns - previous;
        }
        previous = row.time_ns;
        for event in &row.events {
            if let Event::Applied(command) = event {
                demand = command.left_steps_s;
                applied += 1;
                // The actual production PID wide sum, not a simulator flag.
                let pid = row.pid.unwrap();
                assert_eq!(pid.saturated, pid.unsaturated != i128::from(pid.output));
                saturated += u64::from(pid.saturated);
            }
        }
        assert_eq!(row.applied_steps_s, Some(demand));
    }
    if demand.unsigned_abs() == 15_000 {
        speed_ns += trial.duration_ns - previous;
    }
    assert!(saturated > 0);
    assert!(speed_ns > 0);
    assert_eq!(trial.applied_samples, applied);
    assert_eq!(trial.saturated_samples, saturated);
    assert_eq!(trial.speed_bound_ns, speed_ns);
}
