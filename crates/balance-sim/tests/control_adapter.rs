use attitude_estimator::{
    AccelerationAid, Calibration, EstimatorConfig, Immobility, ImmobilizationAssertion,
    Measurement, Mounting, SampleTime,
};
use balance_control::{
    ArmAuthorization, Config, EstimatePolicy, EstimatedCycle, EstimatedFault, Gain, VelocityCommand,
};
use balance_sim::acquisition::Schedule;
use balance_sim::control_adapter::{inertial_sample, Adapter, Event, Fault, Latency};
use balance_sim::sensor::{AxisReading, Observation};

fn axis(value: i32) -> AxisReading {
    AxisReading {
        raw_code: 0,
        physical: Some(value),
        saturated: false,
    }
}
fn observation(at: u64) -> Observation {
    Observation {
        acquisition_ns: at,
        accel_ug: [axis(0), axis(0), axis(1_000_000)],
        gyro_mdeg_s: [axis(0); 3],
    }
}
fn schedule(hz: u32) -> Schedule {
    Schedule {
        origin_ns: 0,
        hz,
        latency: Latency::default(),
        delivery_jitter_ns: 0,
        seed: 56,
    }
}
fn adapter(max_age_us: u64, allow: bool) -> Adapter {
    Adapter::new(
        0,
        Config {
            kp: Gain::new(1, 100),
            kd: Gain::new(1, 1000),
            max_steps_s: 400,
            max_abs_angle_mdeg: 20_000,
            max_sample_age_us: max_age_us,
            min_interval_us: 1000,
            max_interval_us: 5000,
            motor_sign: 1,
        },
        EstimatorConfig {
            qualified_gyro_bounds: allow
                .then(|| attitude_estimator::QualifiedGyroBounds::new(0, 0).unwrap()),
            ..Default::default()
        },
        Calibration::IDENTITY,
        Mounting::IDENTITY,
        EstimatePolicy {
            max_abs_lateral_up_q30: 1 << 28,
            allow_qualified_gyro_only: allow,
        },
        None,
    )
    .unwrap()
}
fn advance(a: &mut Adapter, at: u64) -> Vec<Event> {
    let mut result = Vec::new();
    for _ in 0..4096 {
        let Some(t) = a.next_event_ns().unwrap().filter(|t| *t <= at) else {
            result.extend(a.advance_to(at).unwrap());
            return result;
        };
        result.extend(a.advance_to(t).unwrap());
    }
    panic!("event queue made no progress");
}
fn ready(hz: u32, max_age_us: u64) -> (Adapter, u64) {
    ready_policy(hz, max_age_us, false)
}
fn ready_policy(hz: u32, max_age_us: u64, allow: bool) -> (Adapter, u64) {
    let mut a = adapter(max_age_us, allow);
    a.begin_initialization(ImmobilizationAssertion::caller_asserts_physical_immobilization())
        .unwrap();
    let calendar = schedule(hz);
    let mut index = 0;
    loop {
        assert!(index < 10_000, "initialization did not converge");
        let (at, _) = calendar.at(index).unwrap();
        advance(&mut a, at);
        a.initialize_sample(observation(at), Immobility::Maintained)
            .unwrap();
        index += 1;
        if at >= 200_000_000 {
            break;
        }
    }
    loop {
        assert!(index < 10_000, "reference did not become ready");
        let (at, latency) = calendar.at(index).unwrap();
        advance(&mut a, at);
        a.acquire(observation(at), latency, false).unwrap();
        advance(&mut a, at + latency.delivery_ns);
        index += 1;
        if a.snapshot().unwrap().reference_ready {
            break;
        }
    }
    a.arm(ArmAuthorization::caller_asserts_runtime_and_physical_qualification())
        .unwrap();
    (a, index)
}
#[test]
fn t1_rational_acquisition_and_latency_replay() {
    for hz in [208, 416, 833] {
        let mut s = schedule(hz);
        s.delivery_jitter_ns = 30_000;
        for i in 0..10_000 {
            let (at, latency) = s.at(i).unwrap();
            assert_eq!(at, i * 1_000_000_000 / u64::from(hz));
            assert_eq!(s.at(i), Ok((at, latency)));
            assert!((350_000..=380_000).contains(&latency.delivery_ns));
        }
    }
}
#[test]
fn observation_boundary_flags_and_timestamp() {
    let mut o = observation(123_999);
    o.accel_ug[0].saturated = true;
    o.gyro_mdeg_s[2].physical = None;
    let s = inertial_sample(o);
    assert_eq!(s.sample_time, SampleTime::from_us(123));
    assert_eq!(s.specific_force, Measurement::Saturated);
    assert_eq!(s.angular_velocity, Measurement::Invalid);
    assert_eq!(s.acceleration_aid, AccelerationAid::Absent);
}
#[test]
fn t1_real_lifecycle_first_zero_and_transport() {
    for hz in [208, 416, 833] {
        let (mut a, i) = ready(hz, 7000);
        let (at, latency) = schedule(hz).at(i).unwrap();
        advance(&mut a, at);
        a.acquire(observation(at), latency, false).unwrap();
        let entry = at + latency.delivery_ns;
        assert!(advance(&mut a, entry).contains(&Event::Entry(at)));
        assert!(a.snapshot().is_none());
        assert_eq!(a.demand(), None);
        let finish = entry + latency.completion_ns;
        assert!(
            advance(&mut a, finish).contains(&Event::Completed(Ok(EstimatedCycle::Command(
                VelocityCommand::ZERO
            ))))
        );
        assert_eq!(a.demand(), None);
        let applied = finish + latency.transport_ns;
        assert!(advance(&mut a, applied).contains(&Event::Applied(VelocityCommand::ZERO)));
        assert_eq!(a.demand(), Some(VelocityCommand::ZERO));
    }
}
#[test]
fn t1_watchdog_during_real_callback_and_missing() {
    let (mut a, i) = ready(416, 5000);
    let (at, _) = schedule(416).at(i).unwrap();
    let anchor = schedule(416).at(i - 1).unwrap().0 / 1000;
    let expiry = (anchor + 5001) * 1000;
    let entry = expiry - 50_000;
    let latency = Latency {
        delivery_ns: entry - at,
        projection_ns: 40_000,
        completion_ns: 109_000,
        transport_ns: 0,
    };
    advance(&mut a, at);
    a.acquire(observation(at), latency, false).unwrap();
    advance(&mut a, entry);
    assert!(a.snapshot().is_none());
    assert!(advance(&mut a, expiry).contains(&Event::Inhibited(Fault::Watchdog)));
    assert_eq!(a.demand(), None);
    assert!(advance(&mut a, entry + 109_000).contains(&Event::Suppressed(at)));
    assert_eq!(a.fault(), Some(Fault::Watchdog));
    assert!(a.snapshot().is_some());
    a.reset().unwrap();
    assert!(a
        .arm(ArmAuthorization::caller_asserts_runtime_and_physical_qualification())
        .is_err());
    let (mut a, i) = ready(416, 5000);
    let (at, l) = schedule(416).at(i).unwrap();
    advance(&mut a, at);
    assert_eq!(
        a.acquire(observation(at), l, true),
        Ok(Some(Event::Missing(at)))
    );
    let expiry = (schedule(416).at(i - 1).unwrap().0 / 1000 + 5001) * 1000;
    assert!(advance(&mut a, expiry).contains(&Event::Inhibited(Fault::Watchdog)));
}
#[test]
fn t1_inclusive_production_deadline() {
    for (duration, expected) in [
        (250_000, None),
        (251_000, Some(EstimatedFault::ControlDeadline)),
    ] {
        let (mut a, i) = ready(416, 7000);
        let (at, mut latency) = schedule(416).at(i).unwrap();
        latency.completion_ns = duration;
        advance(&mut a, at);
        a.acquire(observation(at), latency, false).unwrap();
        advance(&mut a, at + latency.delivery_ns + duration);
        assert_eq!(a.fault(), expected.map(Fault::Production));
    }
}

#[test]
fn t1_late_transport_and_rejected_interval() {
    let (mut a, i) = ready(208, 7000);
    let (at, mut latency) = schedule(208).at(i).unwrap();
    latency.transport_ns = 8_000_000;
    advance(&mut a, at);
    a.acquire(observation(at), latency, false).unwrap();
    advance(&mut a, at + latency.delivery_ns + latency.completion_ns);
    let expiry = (at / 1000 + 7001) * 1000;
    assert!(advance(&mut a, expiry).contains(&Event::Inhibited(Fault::Watchdog)));
    assert_eq!(a.demand(), None);
    assert!(!advance(
        &mut a,
        at + latency.delivery_ns + latency.completion_ns + latency.transport_ns
    )
    .iter()
    .any(|e| matches!(e, Event::Applied(_))));
    let (mut a, i) = ready(416, 7000);
    let at = schedule(416).at(i - 1).unwrap().0 + 700_000;
    advance(&mut a, at);
    a.acquire(observation(at), Latency::default(), false)
        .unwrap();
    let events = advance(&mut a, at + 1_000_000);
    assert!(
        events.contains(&Event::Completed(Ok(EstimatedCycle::Dropped(
            attitude_estimator::DroppedSample::TooSoon
        ))))
    );
    assert_eq!(a.demand(), None);
    assert_eq!(a.fault(), None);
}

#[test]
fn t1_actual_sensor_pipeline_and_equal_time_order() {
    use balance_sim::observation_pipeline::Pipeline;
    use balance_sim::sensor::{Config as SensorConfig, Ideal, STANDARD_GRAVITY_M_S2};
    use balance_sim::sensor_clock::ClockedSensor;

    let (mut a, index) = ready(416, 7000);
    let ideal = Ideal {
        accel_m_s2: [0.0, 0.0, STANDARD_GRAVITY_M_S2],
        gyro_rad_s: [0.0; 3],
    };
    let mut schedule = schedule(416);
    schedule.latency.delivery_ns = 0;
    let sensor = ClockedSensor::new(SensorConfig::nominal(13), a.time_ns(), 1000, ideal).unwrap();
    let mut pipeline = Pipeline::new(sensor, schedule, index).unwrap();
    let acquisition = schedule.at(index).unwrap().0;
    let mut events = Vec::new();
    let mut actual = None;
    while pipeline.next_event_ns(&a).unwrap() <= acquisition + 109_000 + 541_000 {
        let t = pipeline.next_event_ns(&a).unwrap();
        let (observation, log) = pipeline.advance_to(&mut a, t, ideal, ideal, false).unwrap();
        if observation.is_some() {
            actual = observation;
        }
        events.extend(log);
    }
    assert_eq!(actual.unwrap().acquisition_ns, acquisition);
    let acquired = events
        .iter()
        .position(|v| *v == Event::Acquired(acquisition))
        .unwrap();
    let delivered = events
        .iter()
        .position(|v| *v == Event::Delivered(acquisition))
        .unwrap();
    assert!(acquired < delivered);
    assert!(events.contains(&Event::Applied(VelocityCommand::ZERO)));
}

#[test]
fn t1_external_inhibit_suppresses_successful_busy_call() {
    let (mut a, index) = ready(416, 7000);
    let (at, latency) = schedule(416).at(index).unwrap();
    advance(&mut a, at);
    a.acquire(observation(at), latency, false).unwrap();
    let entry = at + latency.delivery_ns;
    advance(&mut a, entry);
    assert!(a
        .inhibit_at(entry + 50_000)
        .unwrap()
        .contains(&Event::Inhibited(Fault::ExternalInhibit)));
    assert!(a.snapshot().is_none());
    let log = advance(&mut a, entry + latency.completion_ns);
    assert!(log.contains(&Event::Suppressed(at)));
    assert_eq!(a.fault(), Some(Fault::ExternalInhibit));
    assert_eq!(a.demand(), None);
}

#[test]
fn t1_actual_gyro_only_episode_deadline() {
    let (mut a, mut index) = ready_policy(416, 7000, true);
    let origin_us = schedule(416).at(index - 1).unwrap().0 / 1000;
    let expiry = (origin_us + attitude_estimator::GYRO_ONLY_LIMIT_US) * 1000;
    loop {
        let (at, latency) = schedule(416).at(index).unwrap();
        let finish = at + latency.delivery_ns + latency.completion_ns;
        if finish >= expiry {
            break;
        }
        advance(&mut a, at);
        let mut o = observation(at);
        o.accel_ug[0].saturated = true;
        a.acquire(o, latency, false).unwrap();
        advance(&mut a, finish);
        assert!(a.fault().is_none());
        index += 1;
    }
    assert_eq!(a.watchdog_deadline_ns().unwrap(), Some(expiry));
    advance(&mut a, expiry - 1);
    assert_eq!(a.fault(), None);
    assert!(advance(&mut a, expiry).contains(&Event::Inhibited(Fault::Watchdog)));
    assert_eq!(a.demand(), None);
}

#[test]
fn r1_m4_initialization_fault_cancels_applied_and_queued_demand() {
    let (mut a, index) = ready(416, 7000);
    for i in index..index + 2 {
        let (at, latency) = schedule(416).at(i).unwrap();
        advance(&mut a, at);
        let mut o = observation(at);
        o.gyro_mdeg_s[1] = axis(20_000);
        a.acquire(o, latency, false).unwrap();
        advance(&mut a, at + 1_000_000);
    }
    assert!(a.demand().is_some_and(|v| v != VelocityCommand::ZERO));
    let (at, mut latency) = schedule(416).at(index + 2).unwrap();
    latency.transport_ns = 2_000_000;
    advance(&mut a, at);
    a.acquire(observation(at), latency, false).unwrap();
    let finish = at + latency.delivery_ns + latency.completion_ns;
    advance(&mut a, finish);
    assert!(a.demand().is_some_and(|v| v != VelocityCommand::ZERO));
    let error = Fault::Production(EstimatedFault::EstimateNotReady);
    assert_eq!(
        a.initialize_sample(observation(finish), Immobility::Maintained),
        Err(error)
    );
    assert_eq!(a.fault(), Some(error));
    assert_eq!(a.demand(), None);
    assert_eq!(a.next_event_ns().unwrap(), None);
    a.inhibit();
    assert_eq!(a.demand(), None);
    assert!(advance(&mut a, finish + 1_000_000_000).is_empty());
    assert_eq!(a.fault(), Some(error));
    a.reset().unwrap();
    assert_eq!(a.fault(), None);
    assert_eq!(a.demand(), None);
    assert!(a
        .arm(ArmAuthorization::caller_asserts_runtime_and_physical_qualification())
        .is_err());
}

#[test]
fn r1_m14_long_transport_preserves_each_authorized_command() {
    for delay in [2_403_846, 2_404_000, 4_000_000] {
        let (mut a, index) = ready(416, 7000);
        let mut expected = Vec::new();
        let mut observed = Vec::new();
        for i in index..index + 20 {
            let (at, mut latency) = schedule(416).at(i).unwrap();
            latency.transport_ns = delay;
            for e in advance(&mut a, at) {
                if let Event::Applied(v) = e {
                    observed.push(v);
                }
            }
            let mut o = observation(at);
            o.gyro_mdeg_s[1] = axis(1000 * (i - index) as i32);
            a.acquire(o, latency, false).unwrap();
            for e in advance(&mut a, at + latency.delivery_ns + latency.completion_ns) {
                match e {
                    Event::Completed(Ok(EstimatedCycle::Command(v))) => expected.push(v),
                    Event::Applied(v) => observed.push(v),
                    _ => {}
                }
            }
        }
        let (last, latency) = schedule(416).at(index + 19).unwrap();
        for e in advance(
            &mut a,
            last + latency.delivery_ns + latency.completion_ns + delay,
        ) {
            if let Event::Applied(v) = e {
                observed.push(v);
            }
        }
        assert_eq!(expected.len(), 20);
        assert_eq!(observed, expected);
        assert_eq!(a.fault(), None);
    }
}

#[test]
fn r1_m14_reordered_transport_does_not_restore_old_command() {
    let (mut a, index) = ready(416, 7000);
    let (first, mut latency) = schedule(416).at(index).unwrap();
    latency.transport_ns = 4_500_000;
    advance(&mut a, first);
    a.acquire(observation(first), latency, false).unwrap();
    let (second, fast) = schedule(416).at(index + 1).unwrap();
    advance(&mut a, second);
    let mut o = observation(second);
    o.gyro_mdeg_s[1] = axis(20_000);
    a.acquire(o, fast, false).unwrap();
    advance(&mut a, second + 1_000_000);
    let demand = a.demand().unwrap();
    assert_ne!(demand, VelocityCommand::ZERO);
    let late = first + latency.delivery_ns + latency.completion_ns + latency.transport_ns;
    assert!(advance(&mut a, late).contains(&Event::Suppressed(first)));
    assert_eq!(a.demand(), Some(demand));
}

#[test]
fn r1_m16_watchdog_and_reset_boundaries() {
    let (mut a, i) = ready(416, 7000);
    let (at, latency) = schedule(416).at(i).unwrap();
    advance(&mut a, at);
    a.acquire(observation(at), latency, false).unwrap();
    let entry = at + latency.delivery_ns;
    advance(&mut a, entry);
    assert_eq!(a.reset(), Err(Fault::Busy));
    assert!(a.snapshot().is_none());
    advance(&mut a, at + 1_000_000);
    let expiry = (at / 1000 + 7001) * 1000;
    assert_eq!(a.watchdog_deadline_ns().unwrap(), Some(expiry));
    advance(&mut a, expiry - 1);
    assert_eq!(a.fault(), None);
    assert!(a.demand().is_some());
    assert!(advance(&mut a, expiry).contains(&Event::Inhibited(Fault::Watchdog)));
    a.reset().unwrap();
    assert_eq!(a.fault(), None);
    assert!(a
        .begin_initialization(ImmobilizationAssertion::caller_asserts_physical_immobilization())
        .unwrap());
}

#[test]
fn r1_m15_pipeline_inhibition_keeps_shared_clock() {
    use balance_sim::observation_pipeline::Pipeline;
    use balance_sim::sensor::{Config as SensorConfig, Ideal, STANDARD_GRAVITY_M_S2};
    use balance_sim::sensor_clock::ClockedSensor;
    let (mut a, index) = ready(416, 7000);
    let ideal = Ideal {
        accel_m_s2: [0.0, 0.0, STANDARD_GRAVITY_M_S2],
        gyro_rad_s: [0.0; 3],
    };
    let schedule = schedule(416);
    let sensor = ClockedSensor::new(SensorConfig::nominal(13), a.time_ns(), 1000, ideal).unwrap();
    let mut pipeline = Pipeline::new(sensor, schedule, index).unwrap();
    assert_eq!(a.inhibit(), vec![Event::Inhibited(Fault::ExternalInhibit)]);
    for _ in 0..20 {
        let t = pipeline.next_event_ns(&a).unwrap();
        let (_, events) = pipeline.advance_to(&mut a, t, ideal, ideal, false).unwrap();
        assert!(!events.iter().any(|e| matches!(e, Event::Applied(_))));
        assert_eq!(a.demand(), None);
        assert_eq!(a.time_ns(), t);
    }
}

#[test]
fn r1_m16_pipeline_ramp_and_discontinuity() {
    use balance_sim::observation_pipeline::Pipeline;
    use balance_sim::sensor::{
        Config as SensorConfig, Domain, Ideal, Quantizer, STANDARD_GRAVITY_M_S2,
    };
    use balance_sim::sensor_clock::ClockedSensor;
    let calendar = schedule(1000);
    let zero = Ideal::default();
    let left = Ideal {
        accel_m_s2: [1.0, 0.0, 0.0],
        ..zero
    };
    let right = Ideal {
        gyro_rad_s: [0.0, 1.0, 0.0],
        ..left
    };
    let mut cfg = SensorConfig::nominal(13);
    cfg.gyro.filter_tau_s = None;
    let sensor = ClockedSensor::new(cfg, 0, 1, zero).unwrap();
    let mut a = adapter(7000, false);
    let mut pipeline = Pipeline::new(sensor, calendar, 1).unwrap();
    let (o, _) = pipeline
        .advance_to(&mut a, 1_000_000, left, right, false)
        .unwrap();
    let o = o.unwrap();
    let r = std::f64::consts::TAU * 200.0 * 0.001;
    let ramp = 1.0 - (1.0 - (-r).exp()) / r;
    assert_eq!(
        o.accel_ug[0],
        Quantizer::ACCEL_4G
            .quantize(ramp * 1_000_000.0 / STANDARD_GRAVITY_M_S2, Domain::Accel)
            .unwrap()
    );
    assert_eq!(
        o.gyro_mdeg_s[1],
        Quantizer::GYRO_500_DPS
            .quantize(180_000.0 / std::f64::consts::PI, Domain::Gyro)
            .unwrap()
    );
}

#[test]
fn r2_m17_applied_command_expires_despite_fresh_computations() {
    for transport_at_expiry in [false, true] {
        let (mut a, index) = ready(416, 7000);
        let calendar = schedule(416);
        for i in index..index + 2 {
            let (at, latency) = calendar.at(i).unwrap();
            advance(&mut a, at);
            let mut o = observation(at);
            o.gyro_mdeg_s[1] = axis(20_000);
            a.acquire(o, latency, false).unwrap();
            advance(&mut a, at + 1_000_000);
        }
        let demand = a.demand().unwrap();
        assert_ne!(demand, VelocityCommand::ZERO);
        let (last, _) = calendar.at(index + 1).unwrap();
        let expiry = (last / 1000 + 7001) * 1000;
        for i in index + 2..index + 4 {
            let (at, mut latency) = calendar.at(i).unwrap();
            let finish = at + latency.delivery_ns + latency.completion_ns;
            latency.transport_ns = if transport_at_expiry {
                expiry - finish
            } else {
                100_000_000
            };
            advance(&mut a, at);
            a.acquire(observation(at), latency, false).unwrap();
            assert!(advance(&mut a, finish)
                .iter()
                .any(|e| matches!(e, Event::Completed(Ok(EstimatedCycle::Command(_))))));
            assert_eq!(a.demand(), Some(demand));
        }
        assert_eq!(a.watchdog_deadline_ns().unwrap(), Some(expiry));
        advance(&mut a, expiry - 1);
        assert_eq!(a.demand(), Some(demand));
        assert_eq!(
            advance(&mut a, expiry),
            vec![Event::Inhibited(Fault::Watchdog)]
        );
        assert_eq!(a.demand(), None);
        assert_eq!(a.fault(), Some(Fault::Watchdog));
        assert!(advance(&mut a, expiry + 200_000_000).is_empty());
    }
}

#[test]
fn r2_m18_arriving_command_age_boundary_with_fresh_anchor() {
    for age_us in [7000, 7001] {
        let (mut a, index) = ready(416, 7000);
        let calendar = schedule(416);
        let (first, _) = calendar.at(index).unwrap();
        let arrival = (first / 1000 + age_us) * 1000;
        for i in index..index + 3 {
            let (at, mut latency) = calendar.at(i).unwrap();
            let finish = at + latency.delivery_ns + latency.completion_ns;
            latency.transport_ns = if i == index {
                arrival - finish
            } else {
                100_000_000
            };
            advance(&mut a, at);
            a.acquire(observation(at), latency, false).unwrap();
            assert!(advance(&mut a, finish)
                .iter()
                .any(|e| matches!(e, Event::Completed(Ok(EstimatedCycle::Command(_))))));
        }
        assert_eq!(a.demand(), None);
        assert!(a.watchdog_deadline_ns().unwrap().unwrap() > arrival);
        let events = advance(&mut a, arrival);
        if age_us == 7000 {
            assert_eq!(events, vec![Event::Applied(VelocityCommand::ZERO)]);
            assert_eq!(a.demand(), Some(VelocityCommand::ZERO));
            assert_eq!(a.fault(), None);
        } else {
            assert_eq!(events, vec![Event::Inhibited(Fault::Watchdog)]);
            assert_eq!(a.demand(), None);
            assert_eq!(a.fault(), Some(Fault::Watchdog));
        }
    }
}

#[test]
fn r2_m18_simultaneous_transport_keeps_both_commands_in_order() {
    let (mut a, index) = ready(416, 7000);
    let calendar = schedule(416);
    let (first, mut latency) = calendar.at(index).unwrap();
    let (second, fast) = calendar.at(index + 1).unwrap();
    let arrival = second + fast.delivery_ns + fast.completion_ns + fast.transport_ns;
    latency.transport_ns = arrival - first - latency.delivery_ns - latency.completion_ns;
    advance(&mut a, first);
    a.acquire(observation(first), latency, false).unwrap();
    advance(&mut a, second);
    let mut o = observation(second);
    o.gyro_mdeg_s[1] = axis(20_000);
    a.acquire(o, fast, false).unwrap();
    let log = advance(&mut a, second + fast.delivery_ns + fast.completion_ns);
    let command = log
        .iter()
        .find_map(|e| match e {
            Event::Completed(Ok(EstimatedCycle::Command(v))) => Some(*v),
            _ => None,
        })
        .unwrap();
    assert_ne!(command, VelocityCommand::ZERO);
    assert_eq!(a.demand(), None);
    assert_eq!(
        a.advance_to(arrival).unwrap(),
        vec![
            Event::Applied(VelocityCommand::ZERO),
            Event::Applied(command)
        ]
    );
    assert_eq!(a.demand(), Some(command));
    assert_ne!(a.next_event_ns().unwrap(), Some(arrival));
}

#[test]
fn r2_m18_disarm_and_reset_cancel_transport() {
    for reset in [false, true] {
        let (mut a, index) = ready(416, 7000);
        let calendar = schedule(416);
        let (first, fast) = calendar.at(index).unwrap();
        advance(&mut a, first);
        a.acquire(observation(first), fast, false).unwrap();
        advance(&mut a, first + 1_000_000);
        let (second, mut latency) = calendar.at(index + 1).unwrap();
        latency.transport_ns = 4_000_000;
        advance(&mut a, second);
        a.acquire(observation(second), latency, false).unwrap();
        let finish = second + latency.delivery_ns + latency.completion_ns;
        advance(&mut a, finish);
        assert_eq!(a.demand(), Some(VelocityCommand::ZERO));
        assert_eq!(
            a.next_event_ns().unwrap(),
            Some(finish + latency.transport_ns)
        );
        if reset {
            a.reset().unwrap();
        } else {
            a.disarm().unwrap();
        }
        assert_eq!(a.demand(), None);
        assert_eq!(a.next_event_ns().unwrap(), None);
        assert!(advance(&mut a, finish + 100_000_000).is_empty());
        assert_eq!(a.fault(), None);
    }
}

#[test]
fn gui02_committed_cache_survives_equal_time_entry_and_suppression() {
    let (mut a, index) = ready(416, 7000);
    a.observe(Box::new(|_| {})).unwrap();
    let (first, _) = schedule(416).at(index).unwrap();
    let (second, _) = schedule(416).at(index + 1).unwrap();
    let latency = Latency {
        delivery_ns: second - first - 109_000,
        projection_ns: 80_000,
        completion_ns: 109_000,
        transport_ns: 0,
    };
    advance(&mut a, first);
    a.acquire(observation(first), latency, false).unwrap();
    advance(&mut a, second - 109_000);
    assert!(a.snapshot().is_none());
    let next = Latency {
        delivery_ns: 0,
        ..latency
    };
    let events = a
        .advance_boundary(second, Some((observation(second), next, false)))
        .unwrap();
    assert!(events.iter().any(|e| matches!(e, Event::Completed(_))));
    assert!(events.contains(&Event::Entry(second)));
    assert!(a.snapshot().is_none());
    let committed = a.committed_observation().unwrap().attitude;
    assert_eq!(committed.sample_time.unwrap().us(), first / 1000);
    a.inhibit_at(second + 50_000).unwrap();
    advance(&mut a, second + 109_000);
    let stopped = a.committed_observation().unwrap();
    assert_eq!(stopped.attitude, committed);
    assert_eq!(stopped.fault, Some(Fault::ExternalInhibit));
    assert!(!stopped.armed);
}

#[test]
fn gui02_late_delivery_commits_actual_fault_and_raw_timestamp() {
    let (mut a, index) = ready(416, 7000);
    a.observe(Box::new(|_| {})).unwrap();
    let (first, _) = schedule(416).at(index).unwrap();
    let (second, _) = schedule(416).at(index + 1).unwrap();
    advance(&mut a, first);
    let delayed = Latency {
        delivery_ns: second - first + 1_000_000,
        ..Latency::default()
    };
    a.acquire(observation(first), delayed, false).unwrap();
    advance(&mut a, second);
    a.acquire(observation(second), Latency::default(), false)
        .unwrap();
    advance(&mut a, second + 1_109_000);
    let committed = a.committed_observation().unwrap();
    assert_eq!(
        committed.attitude.fault,
        Some(attitude_estimator::EstimatorFault::ClockRegression)
    );
    assert_eq!(committed.attitude.sample_time.unwrap().us(), second / 1000);
    assert_eq!(
        committed.acquisition.unwrap().sample_time.us(),
        first / 1000
    );
    assert!(matches!(committed.fault, Some(Fault::Production(_))));
}
