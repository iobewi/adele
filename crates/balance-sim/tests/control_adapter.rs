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
