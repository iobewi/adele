use balance_sim::clock::periodic_deadline_ns;
use balance_sim::scheduler::{Error, Event, Fault, Kind, Observation, Outcome, Scheduler, Timing};

fn accepted(rate: i32) -> Observation {
    Observation {
        delivery_delay_ns: 0,
        projection_delay_ns: 80_000,
        completion_delay_ns: 109_000,
        transport_delay_ns: 0,
        outcome: Outcome::Accepted {
            rate_steps_s: rate,
            gyro_origin_us: None,
        },
    }
}

fn run(scheduler: &mut Scheduler, until: u64) -> Vec<Event> {
    let mut log = Vec::new();
    while let Some(time) = scheduler.next_event_ns().unwrap() {
        if time > until {
            break;
        }
        log.extend(scheduler.advance_to(time).unwrap());
    }
    log.extend(scheduler.advance_to(until).unwrap());
    log
}

#[test]
fn t1_rational_periods_serial_and_causal_at_three_frequencies() {
    for hz in [416, 208, 833] {
        let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
        let mut previous = 0;
        for n in 1..=10_000_u64 {
            let time = periodic_deadline_ns(0, n, hz).unwrap();
            assert_eq!(
                u128::from(time),
                u128::from(n) * 1_000_000_000 / u128::from(hz)
            );
            let dt_us = time / 1000 - previous / 1000;
            assert!((1000..=5000).contains(&dt_us));
            previous = time;
            // Deterministic nonnegative jitter (not future-derived observation).
            let jitter = ((n * 7919) % 31) * 1000;
            let plan = Observation {
                delivery_delay_ns: jitter,
                transport_delay_ns: 541_000,
                ..accepted(42)
            };
            scheduler.schedule_observation(time, plan).unwrap();
            let log = run(&mut scheduler, time + jitter + 109_000 + 541_000);
            assert_eq!(scheduler.fault(), None);
            assert_eq!(scheduler.demand(), Some(42));
            assert_eq!(
                log.iter().map(|event| event.kind).collect::<Vec<_>>(),
                vec![
                    Kind::Acquired,
                    Kind::Delivered {
                        acquisition_ns: time
                    },
                    Kind::Entry {
                        acquisition_ns: time
                    },
                    Kind::Projection,
                    Kind::Completion,
                    Kind::Accepted,
                    Kind::SerialWatchdog,
                    Kind::Applied { rate_steps_s: 42 }
                ]
            );
            assert_eq!(log[7].time_ns, time + jitter + 650_000);
        }
    }
}

#[test]
fn fault_records_each_waiting_observation_discarded() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(1_000_000, accepted(1))
        .unwrap();
    // Both deliveries occur while the first serial observation is active.
    for acquired in [1_010_000, 1_020_000] {
        scheduler
            .schedule_observation(acquired, accepted(2))
            .unwrap();
    }
    scheduler.schedule_inhibit(1_030_000).unwrap();
    let log = run(&mut scheduler, 1_200_000);
    assert_eq!(scheduler.fault(), Some(Fault::ExternalInhibit));
    let discarded: Vec<_> = log
        .iter()
        .filter_map(|event| match event.kind {
            Kind::SuppressedObservation { acquisition_ns } => Some((event.time_ns, acquisition_ns)),
            _ => None,
        })
        .collect();
    assert_eq!(
        discarded,
        vec![(1_030_000, 1_010_000), (1_030_000, 1_020_000)]
    );
    assert_eq!(scheduler.demand(), None);
}

#[test]
fn obsolete_transport_cannot_win_at_same_timestamp_as_new_completion() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(
            2_000_000,
            Observation {
                transport_delay_ns: 2_000_000,
                ..accepted(1)
            },
        )
        .unwrap();
    scheduler
        .schedule_observation(4_000_000, accepted(2))
        .unwrap();
    let log = run(&mut scheduler, 4_109_000);
    assert_eq!(scheduler.demand(), Some(2));
    assert!(!log.iter().any(|event| matches!(
        event.kind,
        Kind::Applied { rate_steps_s: 1 }
    )));
    assert!(log.iter().any(|event| event.kind == Kind::Suppressed));
}

#[test]
fn dropped_callback_does_not_extend_original_watchdog_deadline() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(
            2_000_000,
            Observation {
                outcome: Outcome::Dropped,
                ..accepted(0)
            },
        )
        .unwrap();
    run(&mut scheduler, 7_000_999);
    assert_eq!(scheduler.fault(), None);
    let log = run(&mut scheduler, 7_001_000);
    assert!(log.contains(&Event {
        time_ns: 7_001_000,
        kind: Kind::Inhibited(Fault::StaleEstimate),
    }));
}

#[test]
fn gyro_only_origin_cannot_be_renewed_by_an_observation() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    for (time, origin) in [(2_000_000, 0), (4_000_000, 1000)] {
        scheduler
            .schedule_observation(
                time,
                Observation {
                    outcome: Outcome::Accepted {
                        rate_steps_s: 5,
                        gyro_origin_us: Some(origin),
                    },
                    ..accepted(5)
                },
            )
            .unwrap();
    }
    let log = run(&mut scheduler, 4_080_000);
    assert!(log.contains(&Event {
        time_ns: 4_080_000,
        kind: Kind::Inhibited(Fault::InvalidObservation),
    }));
}

#[test]
fn stale_reordered_sample_is_rejected_at_projection_with_age_fault() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(
            1_000_000,
            Observation {
                delivery_delay_ns: 9_000_000,
                ..accepted(1)
            },
        )
        .unwrap();
    for time in [3_000_000, 6_000_000, 9_000_000] {
        scheduler
            .schedule_observation(time, accepted(2))
            .unwrap();
    }
    let log = run(&mut scheduler, 10_080_000);
    assert!(log.contains(&Event {
        time_ns: 10_080_000,
        kind: Kind::Inhibited(Fault::StaleEstimate),
    }));
}

#[test]
fn gyro_episode_expires_between_projection_and_completion() {
    let mut scheduler = Scheduler::armed(495_000_000, 495_000, Timing::default(), 8).unwrap();
    scheduler
        .schedule_observation(
            499_900_000,
            Observation {
                outcome: Outcome::Accepted {
                    rate_steps_s: 5,
                    gyro_origin_us: Some(0),
                },
                ..accepted(5)
            },
        )
        .unwrap();
    let log = run(&mut scheduler, 500_009_000);
    assert!(log.contains(&Event {
        time_ns: 500_009_000,
        kind: Kind::Inhibited(Fault::GyroOnlyTimeout),
    }));
    assert_eq!(scheduler.demand(), None);
}

#[test]
fn deadline_inclusive_and_one_microsecond_late_at_both_stages() {
    for (projection, completion, expected) in [
        (250, 250, None),
        (251, 251, Some(Fault::EstimatorDeadline)),
        (109, 250, None),
        (109, 251, Some(Fault::ControlDeadline)),
    ] {
        let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
        scheduler
            .schedule_observation(
                2_000_999,
                Observation {
                    projection_delay_ns: projection * 1000,
                    completion_delay_ns: completion * 1000,
                    ..accepted(9)
                },
            )
            .unwrap();
        run(&mut scheduler, 2_000_999 + completion * 1000);
        assert_eq!(scheduler.fault(), expected);
        assert_eq!(
            scheduler.demand(),
            if expected.is_none() { Some(9) } else { None }
        );
    }
}

#[test]
fn independent_watchdog_expires_mid_cycle_and_suppresses_success() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    // Entry 6900 us, projection 6980, old anchor expires 7001, completion 7009.
    scheduler
        .schedule_observation(
            4_800_000,
            Observation {
                delivery_delay_ns: 2_100_000,
                ..accepted(42)
            },
        )
        .unwrap();
    let log = run(&mut scheduler, 7_000_999);
    assert!(!log.iter().any(|e| matches!(e.kind, Kind::Inhibited(_))));
    assert_eq!(scheduler.demand(), None);
    let at = scheduler.advance_to(7_001_000).unwrap();
    assert_eq!(
        at,
        vec![Event {
            time_ns: 7_001_000,
            kind: Kind::Inhibited(Fault::StaleEstimate)
        }]
    );
    let log = run(&mut scheduler, 7_009_000);
    assert_eq!(
        log.iter().map(|e| e.kind).collect::<Vec<_>>(),
        vec![Kind::Completion, Kind::Suppressed, Kind::SerialWatchdog]
    );
    assert_eq!(scheduler.demand(), None);
    assert_eq!(scheduler.fault(), Some(Fault::StaleEstimate));
    scheduler
        .schedule_observation(8_000_000, accepted(100))
        .unwrap();
    run(&mut scheduler, 8_109_000);
    assert_eq!(scheduler.demand(), None);
}

#[test]
fn late_transport_and_external_inhibit_win_equal_time() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(
            2_000_000,
            Observation {
                transport_delay_ns: 6_892_000,
                ..accepted(10)
            },
        )
        .unwrap();
    let log = run(&mut scheduler, 9_001_000);
    let equal: Vec<_> = log
        .iter()
        .filter(|e| e.time_ns == 9_001_000)
        .map(|e| e.kind)
        .collect();
    assert_eq!(
        equal,
        vec![Kind::Inhibited(Fault::StaleEstimate), Kind::Suppressed]
    );
    assert_eq!(scheduler.demand(), None);
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(2_000_000, accepted(10))
        .unwrap();
    scheduler.schedule_inhibit(2_109_000).unwrap();
    let log = run(&mut scheduler, 2_109_000);
    let equal: Vec<_> = log
        .iter()
        .filter(|e| e.time_ns == 2_109_000)
        .map(|e| e.kind)
        .collect();
    assert_eq!(
        equal,
        vec![
            Kind::Inhibited(Fault::ExternalInhibit),
            Kind::Completion,
            Kind::Suppressed,
            Kind::SerialWatchdog
        ]
    );
}

#[test]
fn drops_missing_invalid_and_interval_do_not_refresh_anchor() {
    for outcome in [Outcome::Dropped, Outcome::Missing] {
        let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
        scheduler
            .schedule_observation(
                2_400_000,
                Observation {
                    outcome,
                    ..accepted(0)
                },
            )
            .unwrap();
        scheduler
            .schedule_observation(4_800_000, accepted(1))
            .unwrap();
        run(&mut scheduler, 4_909_000);
        assert_eq!(scheduler.demand(), Some(1));
        assert_eq!(scheduler.next_event_ns().unwrap(), Some(11_801_000));
    }
    // A missed 208 Hz sample produces an interval above 5000 us.
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(
            4_807_692,
            Observation {
                outcome: Outcome::Missing,
                ..accepted(0)
            },
        )
        .unwrap();
    scheduler
        .schedule_observation(9_615_384, accepted(1))
        .unwrap();
    run(&mut scheduler, 9_724_384);
    assert_eq!(scheduler.fault(), Some(Fault::StaleEstimate));
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(5_001_000, accepted(1))
        .unwrap();
    run(&mut scheduler, 5_110_000);
    assert_eq!(scheduler.fault(), Some(Fault::BadSampleInterval));
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    scheduler
        .schedule_observation(
            2_000_000,
            Observation {
                outcome: Outcome::Invalid,
                ..accepted(0)
            },
        )
        .unwrap();
    run(&mut scheduler, 2_109_000);
    assert_eq!(scheduler.fault(), Some(Fault::InvalidObservation));
}

#[test]
fn gyro_episode_is_absolute_and_expires_at_equality() {
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    let plan = Observation {
        outcome: Outcome::Accepted {
            rate_steps_s: 1,
            gyro_origin_us: Some(0),
        },
        ..accepted(1)
    };
    for n in 1..=199 {
        scheduler.schedule_observation(n * 2_500_000, plan).unwrap();
        run(&mut scheduler, n * 2_500_000 + 109_000);
        assert_eq!(scheduler.fault(), None);
    }
    run(&mut scheduler, 499_999_999);
    assert_eq!(scheduler.fault(), None);
    assert_eq!(scheduler.next_event_ns().unwrap(), Some(500_000_000));
    scheduler.advance_to(500_000_000).unwrap();
    assert_eq!(scheduler.fault(), Some(Fault::GyroOnlyTimeout));
}

#[test]
fn queue_bounds_duplicate_time_and_serial_callback() {
    let mut scheduler = Scheduler::armed(
        0,
        0,
        Timing {
            min_interval_us: 500,
            ..Timing::default()
        },
        16,
    )
    .unwrap();
    scheduler
        .schedule_observation(
            1_000_000,
            Observation {
                delivery_delay_ns: 1_000_000,
                ..accepted(1)
            },
        )
        .unwrap();
    assert_eq!(
        scheduler.schedule_observation(1_000_000, accepted(99)),
        Err(Error::DuplicateAcquisition)
    );
    scheduler
        .schedule_observation(
            1_500_000,
            Observation {
                delivery_delay_ns: 550_000,
                ..accepted(2)
            },
        )
        .unwrap();
    assert_eq!(scheduler.advance_to(1_100_000), Err(Error::TimeRegression));
    let log = run(&mut scheduler, 2_218_000);
    let entries: Vec<_> = log
        .iter()
        .filter(|e| matches!(e.kind, Kind::Entry { .. }))
        .map(|e| e.time_ns)
        .collect();
    assert_eq!(entries, vec![2_000_000, 2_109_000]);
    assert_eq!(scheduler.demand(), Some(2));
    assert_eq!(
        scheduler.schedule_inhibit(2_218_000),
        Err(Error::TimeRegression)
    );
    let mut bounded = Scheduler::armed(0, 0, Timing::default(), 1).unwrap();
    bounded
        .schedule_observation(2_000_000, accepted(1))
        .unwrap();
    assert_eq!(
        bounded.schedule_observation(3_000_000, accepted(2)),
        Err(Error::QueueBudget)
    );
    assert!(Scheduler::armed(u64::MAX, u64::MAX / 1000, Timing::default(), 1).is_err());
}
