use super::{f1, f2, near, q};
use balance_sim::clock::{periodic_deadline_ns, PulseClock, Synchronism};
use balance_sim::integrator::{advance, Error, Limits, Plant};
use balance_sim::mechanics::{Loads, Mechanics, State};
use balance_sim::motor::{
    Command, ElectricalConfiguration, Error as MotorError, ExternalLoads, Knot, Motor, Parameters,
    PhaseStatus, TorqueCurve, YawConstraint,
};

fn mechanical(model: &Mechanics) -> Plant<'_> {
    Plant::Mechanics {
        model,
        loads: Loads::default(),
    }
}

fn limits(max_step_ns: u32) -> Limits {
    Limits {
        max_step_ns,
        ..Limits::default()
    }
}

#[test]
fn m1_and_n2_uniform_translation_integrated() {
    let model = Mechanics::new(f1()).unwrap();
    let initial = State {
        velocity_m_s: 0.1,
        ..State::default()
    };
    let one = advance(
        mechanical(&model),
        initial,
        0,
        1_000_000_000,
        limits(100_000),
    )
    .unwrap();
    assert!(one.termination.is_none());
    near(one.state.position_m, 0.1, 1e-10);
    near(one.state.velocity_m_s, 0.1, 1e-10);
    near(one.state.pitch_rad, 0.0, 1e-12);
    let long = advance(
        mechanical(&model),
        initial,
        0,
        60_000_000_000,
        limits(100_000),
    )
    .unwrap();
    assert!(long.termination.is_none());
    near(long.state.position_m, 6.0, 1e-8);
    near(long.state.pitch_rad, 0.0, 1e-12);
    near(long.state.velocity_m_s, 0.1, 1e-10);
}

#[test]
fn m3_small_angle_growth_and_mirror_symmetry() {
    let model = Mechanics::new(f1()).unwrap();
    let lambda = (2.9_f64 * 2.0 * 9.80665 * 0.15 / (2.9 * 0.075 - 0.3 * 0.3)).sqrt();
    for theta in [-1e-5, 1e-5] {
        let start = State {
            pitch_rad: theta,
            ..State::default()
        };
        let result = advance(mechanical(&model), start, 0, 100_000_000, limits(100_000)).unwrap();
        assert!(result.termination.is_none());
        let oracle = theta * (lambda * 0.1).cosh();
        near(result.state.pitch_rad / oracle, 1.0, 1e-5);
        assert!(result.state.pitch_rad.abs() > theta.abs());
    }
    for theta in [0.05, 0.5] {
        let run = |sign| {
            advance(
                mechanical(&model),
                State {
                    pitch_rad: sign * theta,
                    ..State::default()
                },
                0,
                1_000_000_000,
                limits(100_000),
            )
            .unwrap()
        };
        let pos = run(1.0);
        let neg = run(-1.0);
        assert_eq!(pos.time_ns, neg.time_ns);
        near(pos.state.pitch_rad, -neg.state.pitch_rad, 1e-8);
        near(pos.state.position_m, -neg.state.position_m, 1e-8);
        near(
            pos.state.pitch_rate_rad_s,
            -neg.state.pitch_rate_rad_s,
            1e-8,
        );
        near(pos.state.velocity_m_s, -neg.state.velocity_m_s, 1e-8);
        assert!(pos.termination.is_some());
        assert!(neg.termination.is_some());
    }
}

#[test]
fn m4_conservative_energy_and_dissipative_work_balance() {
    let initial = State {
        pitch_rad: 0.05,
        velocity_m_s: 0.1,
        pitch_rate_rad_s: 0.1,
        ..State::default()
    };
    for (params, conservative) in [(f1(), true), (f2(), false)] {
        let model = Mechanics::new(params).unwrap();
        let plant = mechanical(&model);
        let reference = plant.evaluate(initial).unwrap();
        let mut state = initial;
        let mut energy = reference.energy_j;
        let mut work = 0.0;
        for i in 0..2000 {
            let t = i * 100_000;
            let run = advance(plant, state, t, t + 100_000, limits(100_000)).unwrap();
            assert!(run.termination.is_none());
            if !conservative {
                assert!(run.sample.energy_j <= energy + 1e-10);
            }
            energy = run.sample.energy_j;
            work += run.work_j;
            state = run.state;
            if conservative {
                near(energy, reference.energy_j, 1e-8);
                near(
                    run.sample.mechanics.generalized_momentum_kg_m_s,
                    reference.mechanics.generalized_momentum_kg_m_s,
                    1e-8,
                );
            }
        }
        near(energy - reference.energy_j, work, 1e-7);
    }
}

#[test]
fn m5_initial_invalid_and_adhesion_event_bracket() {
    let mut params = f1();
    params.static_friction = q(0.05);
    let model = Mechanics::new(params).unwrap();
    let plant = mechanical(&model);
    let run = advance(
        plant,
        State {
            pitch_rad: 0.05,
            ..State::default()
        },
        0,
        1_000_000_000,
        limits(100_000),
    )
    .unwrap();
    let stop = run.termination.unwrap();
    assert!(stop.contact.status.exceeds_adhesion);
    assert_eq!(stop.first_unsupported_ns, run.time_ns + 1);
    assert!(run.sample.mechanics.contact.status.is_supported());
    near(
        stop.contact.tangential_n.abs(),
        stop.contact.adhesion_limit_n,
        1e-4,
    );
    let invalid = advance(
        plant,
        State {
            pitch_rad: 1.1,
            ..State::default()
        },
        7,
        100_000,
        Limits::default(),
    )
    .unwrap();
    assert_eq!(invalid.accepted_steps, 0);
    assert_eq!(invalid.termination.unwrap().first_unsupported_ns, 7);
}

fn motor() -> Motor {
    let curve = || {
        TorqueCurve::new(
            [(0.0, 0.3), (10.0, 0.15), (30.0, 0.0)]
                .into_iter()
                .map(|(speed, torque)| Knot {
                    speed_rad_s: q(speed),
                    torque_nm: q(torque),
                })
                .collect(),
        )
        .unwrap()
    };
    Motor::new(Parameters {
        full_steps: 200,
        microsteps: 16,
        electrical: ElectricalConfiguration {
            mode: "synthetic F6".into(),
            current_a: q(1.0),
            voltage_v: q(5.0),
        },
        rotor_curve: curve(),
        command_curve: curve(),
        field_damping_nm_s_rad: q(0.05),
        passive: None,
    })
    .unwrap()
}

type V = [f64; 4];

fn as_vector(s: State) -> V {
    [
        s.position_m,
        s.pitch_rad,
        s.velocity_m_s,
        s.pitch_rate_rad_s,
    ]
}

// Independent frozen-fixture Newton-Euler elimination; no production
// mechanics, motor, or integration routine used by this reference.
fn reference_rhs(y: V, fixture: u8) -> V {
    let [x, theta, v, omega] = y;
    let offset = if fixture == 2 { 0.02 } else { 0.0 };
    let z = 0.15 * theta.cos() - offset * theta.sin();
    let p = offset * theta.cos() + 0.15 * theta.sin();
    let rotor_rate = 20.0 * v - omega;
    let (force, moment, torque) = match fixture {
        2 => (
            -0.2 * v - 0.1 * (100.0 * v).tanh(),
            -0.01 * omega,
            -0.005 * rotor_rate,
        ),
        6 => {
            let speed = rotor_rate.abs();
            let cap = if speed <= 10.0 {
                0.3 - 0.015 * speed
            } else if speed <= 30.0 {
                (30.0 - speed) * 0.0075
            } else {
                0.0
            };
            let delta = 50.0 * (-0.01 - (20.0 * x - theta));
            let torque = cap * delta.sin() - 0.05 * rotor_rate;
            (0.0, 0.0, 2.0 * torque.max(-cap).min(cap))
        }
        _ => (0.0, 0.0, 0.0),
    };
    let wheel_translation = 20.0 * torque + force;
    let body_rotation = 2.0 * 9.80665 * p - torque + moment;
    let arm_mass = 2.0 * z;
    let inertia = 0.03 + 2.0 * (offset * offset + 0.15 * 0.15);
    let total_force = wheel_translation + 2.0 * p * omega * omega;
    // Eliminate lateral axle acceleration first; back substitute into translation.
    let alpha =
        (body_rotation - arm_mass * total_force / 2.9) / (inertia - arm_mass * arm_mass / 2.9);
    let acceleration = (total_force - arm_mass * alpha) / 2.9;
    [v, omega, acceleration, alpha]
}

// Fifth-order Cash-Karp reference, small fixed step. Different stages and
// independent RHS, checked at two resolutions for reference convergence.
fn reference(initial: State, fixture: u8, end: u64, step: u64) -> V {
    let mut y = as_vector(initial);
    let h = step as f64 * 1e-9;
    assert_eq!(end % step, 0);
    for _ in 0..end / step {
        let k1 = reference_rhs(y, fixture);
        let stage = |terms: &[(f64, V)]| {
            std::array::from_fn(|i| y[i] + h * terms.iter().map(|(a, k)| a * k[i]).sum::<f64>())
        };
        let k2 = reference_rhs(stage(&[(1.0 / 5.0, k1)]), fixture);
        let k3 = reference_rhs(stage(&[(3.0 / 40.0, k1), (9.0 / 40.0, k2)]), fixture);
        let k4 = reference_rhs(
            stage(&[(3.0 / 10.0, k1), (-9.0 / 10.0, k2), (6.0 / 5.0, k3)]),
            fixture,
        );
        let k5 = reference_rhs(
            stage(&[
                (-11.0 / 54.0, k1),
                (5.0 / 2.0, k2),
                (-70.0 / 27.0, k3),
                (35.0 / 27.0, k4),
            ]),
            fixture,
        );
        let k6 = reference_rhs(
            stage(&[
                (1631.0 / 55296.0, k1),
                (175.0 / 512.0, k2),
                (575.0 / 13824.0, k3),
                (44275.0 / 110592.0, k4),
                (253.0 / 4096.0, k5),
            ]),
            fixture,
        );
        y = stage(&[
            (37.0 / 378.0, k1),
            (250.0 / 621.0, k3),
            (125.0 / 594.0, k4),
            (512.0 / 1771.0, k6),
        ]);
    }
    y
}

fn difference(a: V, b: V) -> f64 {
    a.into_iter()
        .zip(b)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0_f64, f64::max)
}

#[test]
fn n1_smooth_reference_and_order() {
    for fixture in [1, 2] {
        let model = Mechanics::new(if fixture == 1 { f1() } else { f2() }).unwrap();
        let initial = State {
            pitch_rad: 0.05,
            velocity_m_s: 0.1,
            pitch_rate_rad_s: 0.1,
            ..State::default()
        };
        let end = 200_000_000;
        let oracle = reference(initial, fixture, end, 5_000);
        let finer = reference(initial, fixture, end, 2_500);
        assert!(difference(oracle, finer) <= 1e-8);
        let run = |step| {
            let result = advance(mechanical(&model), initial, 0, end, limits(step)).unwrap();
            assert!(result.termination.is_none());
            difference(as_vector(result.state), finer)
        };
        let coarse = [run(2_000_000), run(1_000_000), run(500_000)];
        for pair in coarse.windows(2) {
            assert!(pair[0] / pair[1] >= 2.0_f64.powf(3.5), "{coarse:?}");
        }
        for step in [100_000, 50_000, 25_000, 12_500] {
            assert!(run(step) <= 1e-6);
        }
        println!("N1 F{fixture}: coarse errors {coarse:?}");
    }
}

#[test]
fn n1_f6_stepper_stages_recompute_torque() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let initial = State {
        pitch_rad: 0.01,
        ..State::default()
    };
    let plant = Plant::Steppers {
        model: &model,
        motors: [&motor; 2],
        commands: [Command {
            enabled: true,
            position_rad: -0.01,
            rate_rad_s: 0.0,
        }; 2],
        loads: ExternalLoads::default(),
        yaw: YawConstraint::None,
    };
    let end = 100_000_000;
    let oracle = reference(initial, 6, end, 5_000);
    let finer = reference(initial, 6, end, 2_500);
    assert!(difference(oracle, finer) <= 1e-8);
    for step in [100_000, 50_000, 25_000, 12_500] {
        let run = advance(plant, initial, 0, end, limits(step)).unwrap();
        assert!(run.termination.is_none());
        let discrepancy = difference(as_vector(run.state), finer);
        assert!(discrepancy <= 1e-6, "step={step}, error={discrepancy:e}");
        println!("N1 F6 h={step} ns: error {discrepancy:e}");
    }
}

#[test]
fn rejects_bad_time_and_budget() {
    let model = Mechanics::new(f1()).unwrap();
    let p = mechanical(&model);
    assert!(matches!(
        advance(p, State::default(), 2, 1, Limits::default()),
        Err(Error::TimeRegression)
    ));
    assert!(matches!(
        advance(p, State::default(), 0, 10, limits(0)),
        Err(Error::InvalidLimits)
    ));
    assert!(matches!(
        advance(p, State::default(), 0, 10, limits(2_000_001)),
        Err(Error::InvalidLimits)
    ));
    assert!(matches!(
        advance(
            p,
            State::default(),
            0,
            1_000_000,
            Limits {
                max_step_ns: 100_000,
                max_trials: 1,
            },
        ),
        Err(Error::TrialBudget)
    ));
}

#[test]
fn pulse_clock_inhibit_clears_fraction_and_negative_rate_is_clipped() {
    let mut clock = PulseClock::new(0, 1000).unwrap();
    assert!(clock.authorize(-2000));
    assert_eq!(clock.rate(), -1000);
    assert_eq!(clock.next_edge_ns().unwrap(), Some(1_000_000));
    assert!(clock.advance_to(500_000).unwrap().is_none());
    clock.disable();
    clock.authorize(-1000);
    assert_eq!(clock.next_edge_ns().unwrap(), Some(1_500_000));
    let before = clock;
    assert_eq!(
        clock.advance_to(1_500_001),
        Err(balance_sim::clock::Error::SkippedEdge)
    );
    assert_eq!(clock, before);
}

#[test]
fn warning_deadline_is_not_renewed_and_crossing_counts_preserve_magnitude() {
    let mut tracker = Synchronism::synchronized(0);
    let phase = |well, warning| PhaseStatus {
        error_electrical_rad: well * std::f64::consts::TAU,
        warning,
        well,
    };
    tracker.observe(10, phase(3.0, true)).unwrap();
    tracker.observe(1000, phase(3.0, true)).unwrap();
    assert_eq!(tracker.crossings(), [3, 0]);
    assert_eq!(tracker.warning_deadline_ns().unwrap(), Some(10_000_010));
    tracker.observe(2000, phase(0.0, false)).unwrap();
    assert_eq!(tracker.crossings(), [3, 3]);
    assert_eq!(tracker.warning_deadline_ns().unwrap(), None);
    tracker.observe(10_000_010, phase(0.0, false)).unwrap();
    assert!(!tracker.persistent_loss());
}

#[test]
fn a1_rational_pulse_timing_and_reversal() {
    for rate in [416, 3200, 15_000, -15_000] {
        let mut scheduler = PulseClock::new(0, 15_000).unwrap();
        assert!(!scheduler.authorize(rate));
        for n in 1..=100_000_i64 {
            let deadline = scheduler.next_edge_ns().unwrap().unwrap();
            let divisor = u64::from(rate.unsigned_abs());
            let expected = (n as u64 * 1_000_000_000).div_ceil(divisor);
            assert_eq!(deadline, expected);
            let edge = scheduler.advance_to(deadline).unwrap().unwrap();
            assert_eq!(edge.count, n * i64::from(rate.signum()));
        }
    }
    let mut scheduler = PulseClock::new(0, 15_000).unwrap();
    scheduler.authorize(100);
    assert!(scheduler.advance_to(5_000_000).unwrap().is_none());
    scheduler.authorize(0);
    assert!(scheduler.advance_to(10_000_000).unwrap().is_none());
    scheduler.authorize(-100);
    assert_eq!(scheduler.next_edge_ns().unwrap(), Some(25_000_000));
    let before = scheduler;
    assert!(scheduler.advance_to(26_000_000).is_err());
    assert_eq!(scheduler, before);
    assert_eq!(scheduler.advance_to(25_000_000).unwrap().unwrap().count, -1);
    scheduler.disable();
    assert_eq!(scheduler.next_edge_ns().unwrap(), None);
    assert!(scheduler.authorize(20_000));
    assert_eq!(scheduler.rate(), 15_000);
}

#[test]
fn t1_non_accumulating_periodic_clock() {
    for hz in [208_u32, 416, 833] {
        let mut last = 0;
        for n in 1..=10_000 {
            let tick = periodic_deadline_ns(0, n, hz).unwrap();
            assert_eq!(tick, n * 1_000_000_000 / u64::from(hz));
            let period_us = tick / 1000 - last / 1000;
            assert!(
                period_us == 1_000_000 / u64::from(hz)
                    || period_us == (1_000_000_u64).div_ceil(u64::from(hz))
            );
            last = tick;
        }
    }
    assert!(periodic_deadline_ns(u64::MAX, 1, 416).is_err());
    assert!(periodic_deadline_ns(0, 1, 0).is_err());
}

#[test]
fn a2_persistence_signed_crossings_and_explicit_reset() {
    let phase = |delta: f64, well: f64| PhaseStatus {
        error_electrical_rad: delta,
        warning: delta.abs() > std::f64::consts::FRAC_PI_2,
        well,
    };
    let mut tracker = Synchronism::synchronized(0);
    tracker.observe(100, phase(2.0, 0.0)).unwrap();
    assert_eq!(tracker.warning_deadline_ns().unwrap(), Some(10_000_100));
    tracker.observe(10_000_099, phase(1.0, 0.0)).unwrap();
    assert!(!tracker.latched_loss());
    tracker.observe(20_000_000, phase(2.0, 0.0)).unwrap();
    tracker.observe(30_000_000, phase(1.0, 0.0)).unwrap();
    assert!(tracker.persistent_loss());
    tracker.observe(30_000_001, phase(3.2, 1.0)).unwrap();
    tracker.observe(30_000_002, phase(3.1, 0.0)).unwrap();
    tracker.observe(30_000_003, phase(-3.2, -1.0)).unwrap();
    assert_eq!(tracker.crossings(), [1, 2]);
    assert!(tracker.slipped());
    let before = tracker;
    assert!(tracker.observe(30_000_002, phase(0.0, 0.0)).is_err());
    assert_eq!(tracker, before);
    assert!(!Synchronism::synchronized(40_000_000).latched_loss());
}

#[test]
fn m6_exact_well_limit_rejected() {
    let mut params = motor().parameters().clone();
    params.full_steps = 4;
    let motor = Motor::new(params).unwrap();
    let limit = (1_u64 << 53) as f64 * std::f64::consts::TAU;
    for sign in [-1.0, 1.0] {
        let command = Command {
            enabled: true,
            position_rad: sign * limit,
            rate_rad_s: 0.0,
        };
        assert_eq!(
            motor.evaluate(command, 0.0, 0.0),
            Err(MotorError::NonfiniteCalculation)
        );
    }
}

#[test]
fn m5_grazing_adhesion_first_crossing_from_independent_reproduction() {
    use balance_sim::motor::Passive;
    let mut params = f1();
    params.static_friction = q(0.280945);
    let model = Mechanics::new(params).unwrap();
    let mut parameters = motor().parameters().clone();
    parameters.passive = Some(Passive {
        detent_nm: q(0.03),
        friction_nm: q(0.005),
        phase_rad: q(0.0),
        smoothing_rad_s: q(0.01),
    });
    let motor = Motor::new(parameters).unwrap();
    let plant = Plant::Steppers {
        model: &model,
        motors: [&motor; 2],
        commands: [Command {
            enabled: true,
            position_rad: -0.07046531023864983,
            rate_rad_s: 0.0,
        }; 2],
        loads: ExternalLoads::default(),
        yaw: YawConstraint::None,
    };
    let initial = State {
        position_m: 0.0,
        pitch_rad: 0.0707567511017686,
        velocity_m_s: 0.290032493258302,
        pitch_rate_rad_s: -2.627359388947411,
    };
    for step in [100_000, 50_000, 25_000] {
        let result = advance(plant, initial, 0, 10_000_000, limits(step)).unwrap();
        let stop = result.termination.unwrap();
        assert!(stop.contact.status.exceeds_adhesion);
        assert_eq!(stop.first_unsupported_ns, result.time_ns + 1);
        assert!(stop.first_unsupported_ns.abs_diff(5_887_455) <= 1000);
        assert!(result.sample.mechanics.contact.status.is_supported());
    }
}

#[test]
fn n1_stiff_passive_friction_matches_independent_reference_or_refuses() {
    use balance_sim::motor::Passive;
    // Independent DOP853 solution, relative tolerance 1e-13, absolute
    // tolerance 1e-15, maximum steps 10 and 5 us agree below 1e-14 SI.
    for (inertia, expected) in [
        (
            0.001,
            [
                1.2875529878474006e-5,
                0.05026348658319459,
                0.0013006611618759363,
                0.026312600714738565,
            ],
        ),
        (
            0.0001,
            [
                1.2988002136207743e-5,
                0.050265531110815526,
                0.0013116133191563549,
                0.02652129768671557,
            ],
        ),
    ] {
        let mut params = f1();
        params.wheel_inertia_kg_m2 = q(inertia);
        params.static_friction = q(1e6);
        let model = Mechanics::new(params).unwrap();
        let mut parameters = motor().parameters().clone();
        parameters.passive = Some(Passive {
            detent_nm: q(0.0),
            friction_nm: q(0.05),
            phase_rad: q(0.0),
            smoothing_rad_s: q(0.001),
        });
        let motor = Motor::new(parameters).unwrap();
        let plant = Plant::Steppers {
            model: &model,
            motors: [&motor; 2],
            commands: [Command {
                enabled: true,
                position_rad: -0.05,
                rate_rad_s: 0.0,
            }; 2],
            loads: ExternalLoads::default(),
            yaw: YawConstraint::None,
        };
        let run = advance(
            plant,
            State {
                pitch_rad: 0.05,
                ..State::default()
            },
            0,
            20_000_000,
            Limits::default(),
        );
        match run {
            Ok(result) => {
                assert!(result.termination.is_none());
                assert!(difference(as_vector(result.state), expected) <= 1e-6);
            }
            Err(Error::UnresolvedEvent) => {}
            Err(error) => panic!("unexpected refusal: {error}"),
        }
    }
}

#[test]
fn drive_executes_step_edges_only_after_previous_interval() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let mut drive =
        balance_sim::drive::Drive::synchronized(&model, &motor, State::default(), 0, 15_000)
            .unwrap();
    assert!(!drive.authorize(true, 1000).unwrap());
    let first = drive
        .advance_to(
            &model,
            &motor,
            999_999,
            ExternalLoads::default(),
            limits(100_000),
        )
        .unwrap();
    assert_eq!(first.step_edges, 0);
    assert_eq!(drive.count(), 0);
    let at = drive
        .advance_to(
            &model,
            &motor,
            1_000_000,
            ExternalLoads::default(),
            limits(100_000),
        )
        .unwrap();
    assert_eq!(at.step_edges, 1);
    assert_eq!(drive.count(), 1);
    let mut paused = drive;
    paused.authorize(false, 0).unwrap();
    let stop = paused
        .advance_to(
            &model,
            &motor,
            2_000_000,
            ExternalLoads::default(),
            limits(100_000),
        )
        .unwrap();
    assert_eq!(stop.step_edges, 0);
    assert_eq!(paused.count(), 1);
    assert_eq!(stop.sample.motors.unwrap()[0].electromagnetic_nm, 0.0);
}

#[test]
fn slewed_drive_executes_final_edge_at_zero_rate_unless_inhibited() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let loads = ExternalLoads::default();
    let l = Limits::default();
    for sign in [-1, 1] {
        let mut drive = balance_sim::drive::Drive::synchronized_slewed(
            &model,
            &motor,
            State::default(),
            0,
            15_000,
            1000.0 * motor.step_increment_rad(),
        )
        .unwrap();
        drive.authorize(true, sign * 100).unwrap();
        let first = drive
            .advance_to(&model, &motor, 100_000_000, loads, l)
            .unwrap();
        assert!(first.termination.is_none());
        // The signed area under the triangular rate profile is ten steps.
        drive.authorize(true, 0).unwrap();
        let before = drive
            .advance_to(&model, &motor, 199_999_999, loads, l)
            .unwrap();
        assert!(before.termination.is_none());
        assert_eq!(drive.count(), i64::from(sign) * 9);
        let mut inhibited = drive;
        let stopped = inhibited
            .advance_to_inhibit(&model, &motor, 200_000_000, loads, l)
            .unwrap();
        assert_eq!(stopped.step_edges, 0);
        assert_eq!(inhibited.count(), i64::from(sign) * 9);
        let at = drive
            .advance_to(&model, &motor, 200_000_000, loads, l)
            .unwrap();
        assert!(at.termination.is_none());
        assert_eq!(at.step_edges, 1);
        assert_eq!(drive.count(), i64::from(sign) * 10);
        assert_eq!(drive.rate_steps_s(), 0.0);
        let held = drive
            .advance_to(&model, &motor, 300_000_000, loads, l)
            .unwrap();
        assert!(held.termination.is_none());
        assert_eq!(held.step_edges, 0);
        assert_eq!(drive.count(), i64::from(sign) * 10);
    }
}

#[test]
fn drive_observes_each_step_at_its_timestamp_and_initializes_relative_phase() {
    use balance_sim::drive::Drive;
    let model = Mechanics::new(f1()).unwrap();
    let mut params = motor().parameters().clone();
    let zero = TorqueCurve::new(vec![
        Knot {
            speed_rad_s: q(0.0),
            torque_nm: q(0.0),
        },
        Knot {
            speed_rad_s: q(30.0),
            torque_nm: q(0.0),
        },
    ])
    .unwrap();
    params.rotor_curve = zero.clone();
    params.command_curve = zero;
    let motor = Motor::new(params).unwrap();
    let no = ExternalLoads::default();
    let limits = Limits::default();
    let displaced = State {
        position_m: 0.1,
        pitch_rad: 0.02,
        ..State::default()
    };
    let mut drive = Drive::synchronized(&model, &motor, displaced, 0, 15_000).unwrap();
    let at = drive.advance_to(&model, &motor, 0, no, limits).unwrap();
    assert_eq!(at.sample.motors.unwrap()[0].phase.error_electrical_rad, 0.0);
    for sign in [-1, 1] {
        let mut drive = Drive::synchronized(&model, &motor, State::default(), 0, 15_000).unwrap();
        drive.authorize(true, sign * 1000).unwrap();
        for n in 1..=34 {
            let result = drive
                .advance_to(&model, &motor, n * 1_000_000, no, limits)
                .unwrap();
            assert_eq!(result.step_edges, 1);
            let well = result.sample.motors.unwrap()[0].phase.well as i64;
            let expected = if well >= 0 {
                [well.unsigned_abs(), 0]
            } else {
                [0, well.unsigned_abs()]
            };
            assert_eq!(drive.synchronism().crossings(), expected);
        }
    }
}

#[test]
fn drive_latches_transient_internal_warning_even_when_cleared_at_horizon() {
    use balance_sim::drive::Drive;
    let mut params = f1();
    params.static_friction = q(1e6);
    let model = Mechanics::new(params).unwrap();
    let motor = motor();
    // Independent DOP853: warning from about 9.92 to 35.18 ms;
    // maximum electrical phase magnitude 2.229 rad, no well crossing.
    let initial = State {
        pitch_rad: -0.02690777444217568,
        velocity_m_s: -0.10585575322012783,
        pitch_rate_rad_s: 1.923867765287273,
        ..State::default()
    };
    let mut drive = Drive::synchronized(&model, &motor, initial, 0, 15_000).unwrap();
    drive.authorize(true, 0).unwrap();
    let result = drive
        .advance_to(
            &model,
            &motor,
            40_000_000,
            ExternalLoads::default(),
            Limits::default(),
        )
        .unwrap();
    assert!(result.termination.is_none());
    assert!(!result.sample.motors.unwrap()[0].phase.warning);
    assert!(!drive.synchronism().slipped());
    assert!(drive.synchronism().persistent_loss());
}

#[test]
fn driver_inhibit_does_not_evaluate_an_intermediate_energized_hold() {
    use balance_sim::drive::Drive;
    let mut params = f1();
    params.static_friction = q(0.05);
    let model = Mechanics::new(params).unwrap();
    let motor = motor();
    let initial = State {
        velocity_m_s: 0.1,
        ..State::default()
    };
    let mut drive = Drive::synchronized(&model, &motor, initial, 0, 15_000).unwrap();
    // Field speed matches relative rotor speed (about 2 rad/s). Inhibiting
    // must not briefly apply energized zero-rate damping at the boundary.
    drive.authorize(true, 1019).unwrap();
    let result = drive
        .advance_to_inhibit(
            &model,
            &motor,
            1,
            ExternalLoads::default(),
            Limits::default(),
        )
        .unwrap();
    assert!(result.termination.is_none());
    assert_eq!(result.sample.motors.unwrap()[0].available_nm, 0.0);
    assert_eq!(drive.rate_steps_s(), 0.0);
}

#[test]
fn drive_tracks_internal_well_crossings_work_and_contact_latch() {
    use balance_sim::drive::Drive;
    let mut params = f1();
    params.static_friction = q(1e6);
    let model = Mechanics::new(params).unwrap();
    let motor = motor();
    let no = ExternalLoads::default();
    let l = Limits::default();
    let initial = State {
        velocity_m_s: 1.0,
        ..State::default()
    };
    let mut drive = Drive::synchronized(&model, &motor, initial, 0, 15_000).unwrap();
    drive.authorize(true, 0).unwrap();
    let held = drive.advance_to(&model, &motor, 20_000_000, no, l).unwrap();
    assert_eq!(held.step_edges, 0);
    assert_eq!(drive.synchronism().crossings(), [0, 3]);
    near(held.work_j, -6.152295e-2, 1e-7);

    let initial = State {
        pitch_rad: 0.02,
        ..State::default()
    };
    let mut drive = Drive::synchronized(&model, &motor, initial, 0, 15_000).unwrap();
    drive.authorize(true, 2000).unwrap();
    let driven = drive.advance_to(&model, &motor, 20_000_000, no, l).unwrap();
    assert_eq!(driven.step_edges, 40);
    near(driven.work_j, 1.561309e-2, 1e-7);
    let inhibited = drive
        .advance_to_inhibit(&model, &motor, 20_100_000, no, l)
        .unwrap();
    assert_eq!(inhibited.sample.motors.unwrap()[0].available_nm, 0.0);

    let mut params = f1();
    params.static_friction = q(0.05);
    let model = Mechanics::new(params).unwrap();
    let initial = State {
        pitch_rad: 0.05,
        ..State::default()
    };
    let mut drive = Drive::synchronized(&model, &motor, initial, 0, 15_000).unwrap();
    let result = drive
        .advance_to(&model, &motor, 1_000_000_000, no, l)
        .unwrap();
    assert!(result.termination.is_some());
    assert!(drive.authorize(true, 100).is_err());
    assert!(drive
        .advance_to(&model, &motor, 1_000_000_001, no, l)
        .is_err());
}

#[test]
fn slewed_drive_has_no_instantaneous_rate_jump() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let mut drive = balance_sim::drive::Drive::synchronized_slewed(
        &model,
        &motor,
        State::default(),
        0,
        15_000,
        20.0,
    )
    .unwrap();
    drive.authorize(true, 1000).unwrap();
    assert_eq!(drive.rate_steps_s(), 0.0);
    let report = drive
        .advance_to(
            &model,
            &motor,
            1_000_000,
            ExternalLoads::default(),
            limits(100_000),
        )
        .unwrap();
    assert_eq!(report.step_edges, 0);
    assert!(report.termination.is_none());
    near(
        drive.rate_steps_s() * motor.step_increment_rad(),
        0.02,
        1e-10,
    );
    // Relative damping reacts to the *gradually* moving field before
    // the first discrete phase increment.
    assert!(report.state.velocity_m_s > 0.0);
    drive.authorize(true, -1000).unwrap();
    let rate = drive.rate_steps_s();
    assert!(rate > 0.0);
    drive.authorize(false, 0).unwrap();
    assert_eq!(drive.rate_steps_s(), 0.0);
}

#[test]
fn a2_continuous_phase_unloaded_rotor_ramp() {
    let motor = motor();
    let inertia = f1().wheel_inertia_kg_m2.value / 2.0;
    let field = |t: f64| {
        if t <= 20.0 {
            (0.5 * t * t, t)
        } else {
            (200.0 + 20.0 * (t - 20.0), 20.0)
        }
    };
    for sign in [-1.0, 1.0] {
        let derivative = |t: f64, y: [f64; 2]| {
            let (position, rate) = field(t);
            let sample = motor
                .evaluate(
                    Command {
                        enabled: true,
                        position_rad: sign * position,
                        rate_rad_s: sign * rate,
                    },
                    y[0],
                    y[1],
                )
                .unwrap();
            assert_eq!(sample.phase.well, 0.0);
            [y[1], sample.transmitted_nm / inertia]
        };
        let h = 0.0001;
        let mut y = [0.0; 2];
        let mut tracker = Synchronism::synchronized(0);
        for k in 0..210_000 {
            let t = f64::from(k) * h;
            let a = derivative(t, y);
            let b = derivative(t + h / 2.0, std::array::from_fn(|i| y[i] + h * a[i] / 2.0));
            let c = derivative(t + h / 2.0, std::array::from_fn(|i| y[i] + h * b[i] / 2.0));
            let d = derivative(t + h, std::array::from_fn(|i| y[i] + h * c[i]));
            y = std::array::from_fn(|i| y[i] + h * (a[i] + 2.0 * b[i] + 2.0 * c[i] + d[i]) / 6.0);
            let (position, rate) = field(f64::from(k + 1) * h);
            let sample = motor
                .evaluate(
                    Command {
                        enabled: true,
                        position_rad: sign * position,
                        rate_rad_s: sign * rate,
                    },
                    y[0],
                    y[1],
                )
                .unwrap();
            tracker
                .observe(u64::try_from(k + 1).unwrap() * 100_000, sample.phase)
                .unwrap();
        }
        assert!(!tracker.latched_loss());
        near(y[1], sign * 20.0, 0.1);
    }
}

#[test]
fn anchor_reaction_matches_fixed_pivot_and_preserves_axle_position() {
    use balance_sim::constraint::{Mode, Reaction};
    let model = Mechanics::new(f1()).unwrap();
    let initial = State {
        position_m: 0.32,
        pitch_rad: 0.1,
        pitch_rate_rad_s: -0.2,
        ..State::default()
    };
    let loads = Loads {
        motor_torque_nm: 0.02,
        axle_force_n: 0.3,
        body_moment_nm: -0.04,
    };
    let mode = Mode::Anchored { loads };
    let point = mode.evaluate(&model, initial).unwrap();
    let (sin, cos) = initial.pitch_rad.sin_cos();
    let tdd = (2.0 * 9.80665 * 0.15 * sin - 0.04 - 0.02) / 0.075;
    let force = 0.3 * cos * tdd - 0.02 / 0.05 - 0.3 - 0.3 * sin * initial.pitch_rate_rad_s.powi(2);
    let Reaction::AnchorForceN(actual) = point.reaction else {
        panic!("missing anchor force");
    };
    near(actual, force, 1e-12);
    near(point.mechanics.pitch_acceleration_rad_s2, tdd, 1e-12);
    near(point.mechanics.axle_acceleration_m_s2, 0.0, 1e-12);
    near(
        point.power_w,
        (loads.body_moment_nm - loads.motor_torque_nm) * initial.pitch_rate_rad_s,
        1e-12,
    );
    let report = advance(
        Plant::Constrained {
            model: &model,
            mode,
        },
        initial,
        0,
        50_000_000,
        limits(100_000),
    )
    .unwrap();
    assert!(report.termination.is_none());
    assert_eq!(report.state.position_m, initial.position_m);
    assert_eq!(report.state.velocity_m_s, 0.0);
    near(
        report.sample.energy_j - point.energy_j,
        report.work_j,
        1e-10,
    );
    assert_eq!(
        mode.evaluate(
            &model,
            State {
                velocity_m_s: 0.1,
                ..initial
            }
        ),
        Err(balance_sim::constraint::Error::IncompatibleVelocity)
    );
}

#[test]
fn jam_is_relative_rotation_not_fixed_axle_and_reaction_does_no_work() {
    use balance_sim::constraint::{Mode, Reaction};
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    for sign in [-1.0, 1.0] {
        let initial = State {
            pitch_rad: sign * 0.12,
            position_m: 0.05 * sign * 0.12,
            velocity_m_s: 0.05 * sign * 0.2,
            pitch_rate_rad_s: sign * 0.2,
        };
        let command = Command {
            enabled: true,
            position_rad: sign * 0.02,
            rate_rad_s: sign * 2.0,
        };
        let mode = Mode::Jam {
            motor: &motor,
            command,
            loads: ExternalLoads {
                axle_force_n: sign * 0.1,
                body_moment_nm: sign * 0.02,
            },
        };
        let p = mode.evaluate(&model, initial).unwrap();
        let b = 0.3 * initial.pitch_rad.cos();
        let h_x = sign * 0.1 + 0.3 * initial.pitch_rad.sin() * 0.2_f64.powi(2);
        let h_t = sign * 0.02 + 2.941995 * initial.pitch_rad.sin();
        let tdd = (0.05 * h_x + h_t) / (2.9 * 0.05_f64.powi(2) + 2.0 * b * 0.05 + 0.075);
        let motor_torque = 2.0 * p.motors.unwrap()[0].transmitted_nm;
        let expected = 0.05 * ((2.9 * 0.05 + b) * tdd - h_x) - motor_torque;
        let Reaction::JamTorqueNm(actual) = p.reaction else {
            panic!("missing jam reaction");
        };
        near(actual, expected, 1e-12);
        near(p.mechanics.pitch_acceleration_rad_s2, tdd, 1e-12);
        near(p.mechanics.axle_acceleration_m_s2, 0.05 * tdd, 1e-12);
        near(
            p.power_w,
            sign * 0.1 * initial.velocity_m_s + sign * 0.02 * initial.pitch_rate_rad_s,
            1e-12,
        );
        let report = advance(
            Plant::Constrained {
                model: &model,
                mode,
            },
            initial,
            0,
            50_000_000,
            limits(100_000),
        )
        .unwrap();
        assert!(report.termination.is_none());
        assert_ne!(report.state.position_m, initial.position_m);
        near(report.sample.mechanics.rotor_angle_rad, 0.0, 1e-12);
        near(report.sample.mechanics.rotor_rate_rad_s, 0.0, 1e-12);
        near(report.sample.energy_j - p.energy_j, report.work_j, 1e-10);
    }
}

#[test]
fn ideal_speed_constraint_matches_reduced_equation_and_ramp() {
    use balance_sim::constraint::{Mode, Reaction};
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    for sign in [-1.0, 1.0] {
        let mode = Mode::Ideal {
            motor: &motor,
            enabled: true,
            rate_rad_s: 0.0,
            acceleration_rad_s2: sign,
            slew_limit_rad_s2: 20.0,
            loads: ExternalLoads::default(),
        };
        let initial = State::default();
        let p = mode.evaluate(&model, initial).unwrap();
        let tdd = -0.02225 / 0.11225 * sign;
        let expected = 0.05 * (2.9 * 0.05 * (tdd + sign) + 0.3 * tdd) / 2.0;
        let Reaction::IdealTorque {
            per_wheel_nm,
            available_nm,
        } = p.reaction
        else {
            panic!("missing ideal effort");
        };
        near(per_wheel_nm, expected, 1e-12);
        near(available_nm, 0.3, 1e-12);
        near(p.mechanics.pitch_acceleration_rad_s2, tdd, 1e-12);
        assert!(p.motors.is_none());
        let report = advance(
            Plant::Constrained {
                model: &model,
                mode,
            },
            initial,
            0,
            20_000_000,
            limits(100_000),
        )
        .unwrap();
        assert!(report.termination.is_none());
        near(report.sample.mechanics.rotor_rate_rad_s, 0.02 * sign, 1e-12);
        near(
            report.sample.mechanics.rotor_angle_rad,
            0.5 * 0.02_f64.powi(2) * sign,
            1e-12,
        );
        near(report.sample.energy_j - p.energy_j, report.work_j, 1e-10);
    }
}

#[test]
fn ideal_motor_accounts_for_passive_reaction_and_rejects_outside_curve() {
    use balance_sim::constraint::{Error as ConstraintError, Mode, Reaction};
    use balance_sim::motor::Passive;
    let mut params = f1();
    params.static_friction = q(1e6);
    let model = Mechanics::new(params).unwrap();
    let bare = motor();
    let mut params = bare.parameters().clone();
    params.passive = Some(Passive {
        detent_nm: q(0.03),
        friction_nm: q(0.005),
        phase_rad: q(0.4),
        smoothing_rad_s: q(0.05),
    });
    let passive = Motor::new(params).unwrap();
    let initial = State {
        velocity_m_s: 0.15,
        pitch_rad: 0.02,
        ..State::default()
    };
    let mode = |motor, rate_rad_s, acceleration_rad_s2| Plant::Constrained {
        model: &model,
        mode: Mode::Ideal {
            motor,
            enabled: true,
            rate_rad_s,
            acceleration_rad_s2,
            slew_limit_rad_s2: 20.0,
            loads: ExternalLoads::default(),
        },
    };
    let plain = mode(&bare, 3.0, 5.0).evaluate(initial).unwrap();
    let plant = mode(&passive, 3.0, 5.0);
    let with = plant.evaluate(initial).unwrap();
    let torque = |point: balance_sim::integrator::Point| match point.reaction.unwrap() {
        Reaction::IdealTorque { per_wheel_nm, .. } => per_wheel_nm,
        _ => panic!("expected ideal reaction"),
    };
    let passive_torque =
        -0.03 * (-200.0_f64 * initial.pitch_rad + 0.4).sin() - 0.005 * (3.0_f64 / 0.05).tanh();
    near(torque(plain) - torque(with), passive_torque, 1e-10);
    let result = advance(plant, initial, 0, 20_000_000, Limits::default()).unwrap();
    near(result.work_j, result.sample.energy_j - with.energy_j, 1e-7);

    let mut params = bare.parameters().clone();
    let curve = TorqueCurve::new(vec![
        Knot {
            speed_rad_s: q(0.0),
            torque_nm: q(0.3),
        },
        Knot {
            speed_rad_s: q(10.0),
            torque_nm: q(0.15),
        },
    ])
    .unwrap();
    params.rotor_curve = curve.clone();
    params.command_curve = curve;
    let narrow = Motor::new(params).unwrap();
    let outside = State {
        velocity_m_s: 11.0 * 0.05,
        ..State::default()
    };
    assert_eq!(
        mode(&narrow, 11.0, 0.0).evaluate(outside),
        Err(Error::Constraint(ConstraintError::OutsideEnvelope))
    );
}

#[test]
fn ideal_rejects_impossible_torque_speed_acceleration_and_disabled() {
    use balance_sim::constraint::{Error as ConstraintError, Mode};
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let mode = |enabled, rate_rad_s, acceleration_rad_s2, moment| Mode::Ideal {
        motor: &motor,
        enabled,
        rate_rad_s,
        acceleration_rad_s2,
        slew_limit_rad_s2: 20.0,
        loads: ExternalLoads {
            body_moment_nm: moment,
            ..ExternalLoads::default()
        },
    };
    let state = State::default();
    assert_eq!(
        mode(false, 0.0, 0.0, 0.0).evaluate(&model, state),
        Err(ConstraintError::DisabledIdeal)
    );
    assert_eq!(
        mode(true, 0.0, 20.01, 0.0).evaluate(&model, state),
        Err(ConstraintError::IncompatibleAcceleration)
    );
    assert_eq!(
        mode(true, 1.0, 0.0, 0.0).evaluate(&model, state),
        Err(ConstraintError::IncompatibleVelocity)
    );
    let state_fast = State {
        velocity_m_s: 31.0 * 0.05,
        ..state
    };
    assert_eq!(
        mode(true, 31.0, 0.0, 0.0).evaluate(&model, state_fast),
        Err(ConstraintError::InvalidDemand)
    );
    for sign in [-1.0, 1.0] {
        let mode = mode(true, 0.0, 0.0, sign * 10.0);
        let result = mode.evaluate(&model, state);
        assert!(matches!(
            result,
            Err(ConstraintError::IncompatibleTorque { .. })
        ));
        assert!(matches!(
            advance(
                Plant::Constrained {
                    model: &model,
                    mode
                },
                state,
                0,
                100_000,
                limits(100_000)
            ),
            Err(Error::Constraint(
                ConstraintError::IncompatibleTorque { .. }
            ))
        ));
    }
}

#[test]
fn jam_mismatch_exact_threshold_persistence_and_reset() {
    use balance_sim::constraint::JamMonitor;
    for sign in [-1.0, 1.0] {
        let mut monitor = JamMonitor::new(0);
        monitor.observe(0, sign * 0.999, 0.0).unwrap();
        assert_eq!(monitor.deadline_ns().unwrap(), None);
        monitor.observe(1, sign, 0.01).unwrap();
        assert_eq!(monitor.deadline_ns().unwrap(), None);
        monitor.observe(2, sign, 0.0099).unwrap();
        assert_eq!(monitor.deadline_ns().unwrap(), Some(10_000_002));
        monitor.observe(10_000_001, sign, 0.0).unwrap();
        assert!(!monitor.mismatch());
        monitor.observe(10_000_002, 0.0, 0.0).unwrap();
        assert!(monitor.mismatch());
        monitor.observe(20_000_002, 0.0, 0.0).unwrap();
        assert!(monitor.mismatch());
        assert!(!JamMonitor::new(20_000_002).mismatch());
        let mut interrupted = JamMonitor::new(0);
        interrupted.observe(0, sign, 0.0).unwrap();
        interrupted.observe(9_999_999, 0.0, 0.0).unwrap();
        interrupted.observe(10_000_000, sign, 0.0).unwrap();
        assert!(!interrupted.mismatch());
        assert_eq!(interrupted.deadline_ns().unwrap(), Some(20_000_000));
    }
}

#[test]
fn jam_deadline_is_recorded_during_integration_and_survives_segmentation() {
    use balance_sim::constraint::{JamMonitor, Mode};
    use balance_sim::integrator::advance_monitored_jam;
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let plant = |rate_rad_s| Plant::Constrained {
        model: &model,
        mode: Mode::Jam {
            motor: &motor,
            command: Command {
                enabled: true,
                position_rad: 0.0,
                rate_rad_s,
            },
            loads: ExternalLoads::default(),
        },
    };
    for sign in [-1.0, 1.0] {
        let l = limits(97_000);
        let full = advance(plant(sign * 5.0), State::default(), 0, 50_000_000, l).unwrap();
        assert!(full.termination.is_none());
        assert_eq!(full.jam_mismatch_ns, Some(10_000_000));
        let mut monitor = JamMonitor::new(0);
        let mut state = State::default();
        for (start, end, rate, expected) in [
            (0, 9_999_999, sign, None),
            (9_999_999, 10_000_000, 0.0, None),
            (10_000_000, 19_999_999, sign, None),
            (19_999_999, 20_000_000, sign, Some(20_000_000)),
            (20_000_000, 21_000_000, sign, None),
        ] {
            let result =
                advance_monitored_jam(plant(rate), state, start, end, l, &mut monitor).unwrap();
            assert!(result.termination.is_none());
            assert_eq!(result.jam_mismatch_ns, expected);
            state = result.state;
        }
        assert!(monitor.mismatch());
    }
}

#[test]
fn scheduler_external_inhibit_wins_before_step_and_load_is_not_retroactive() {
    use balance_sim::drive::Drive;
    use balance_sim::scheduler::{Fault, Observation, Outcome, Scheduler, Timing};
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let l = Limits::default();
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 16).unwrap();
    let mut drive = Drive::synchronized(&model, &motor, State::default(), 0, 15_000).unwrap();
    scheduler
        .schedule_observation(
            2_000_000,
            Observation {
                delivery_delay_ns: 0,
                projection_delay_ns: 80_000,
                completion_delay_ns: 109_000,
                transport_delay_ns: 1_891_000,
                outcome: Outcome::Accepted {
                    rate_steps_s: 1000,
                    gyro_origin_us: None,
                },
            },
        )
        .unwrap();
    scheduler.schedule_inhibit(5_000_000).unwrap();
    while let Some(time) = scheduler.next_event_ns().unwrap() {
        if time > 5_000_000 {
            break;
        }
        scheduler
            .advance_drive(&mut drive, &model, &motor, time, l)
            .unwrap();
    }
    assert_eq!(drive.count(), 0);
    assert_eq!(scheduler.fault(), Some(Fault::ExternalInhibit));

    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 8).unwrap();
    let mut drive = Drive::synchronized(&model, &motor, State::default(), 0, 15_000).unwrap();
    scheduler
        .schedule_disturbance(
            500_000,
            ExternalLoads {
                axle_force_n: 1.0,
                body_moment_nm: 0.0,
            },
        )
        .unwrap();
    let (result, _) = scheduler
        .advance_drive(&mut drive, &model, &motor, 500_000, l)
        .unwrap();
    assert_eq!(result.state, State::default());
    assert!(result.sample.mechanics.axle_acceleration_m_s2 > 0.0);
}

#[test]
fn scheduler_inhibits_unrequested_motion_and_latches_internal_contact_loss() {
    use balance_sim::drive::Drive;
    use balance_sim::scheduler::{Fault, Scheduler, Timing};
    let mut params = f1();
    params.static_friction = q(1e6);
    params.pitch_guard_rad = Some(q(0.4001));
    let model = Mechanics::new(params).unwrap();
    let motor = motor();
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 8).unwrap();
    let mut drive = Drive::synchronized(&model, &motor, State::default(), 0, 15_000).unwrap();
    drive.authorize(true, 5000).unwrap();
    scheduler
        .advance_drive(&mut drive, &model, &motor, 1_000_000, Limits::default())
        .unwrap();
    assert_eq!(drive.count(), 0);

    let initial = State {
        pitch_rad: 0.4,
        ..State::default()
    };
    let mut scheduler = Scheduler::armed(0, 0, Timing::default(), 8).unwrap();
    let mut drive = Drive::synchronized(&model, &motor, initial, 0, 15_000).unwrap();
    let end = scheduler.next_event_ns().unwrap().unwrap();
    let (result, _) = scheduler
        .advance_drive(&mut drive, &model, &motor, end, Limits::default())
        .unwrap();
    assert!(result.termination.is_some());
    assert_eq!(scheduler.fault(), Some(Fault::Contact));
}

#[test]
fn scheduler_watchdog_precedes_coincident_step_on_actual_drive() {
    use balance_sim::scheduler::{Fault, Observation, Outcome, Scheduler, Timing};
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let mut drive =
        balance_sim::drive::Drive::synchronized(&model, &motor, State::default(), 0, 15_000)
            .unwrap();
    let timing = Timing {
        min_interval_us: 1000,
        max_interval_us: 1000,
        max_age_us: 1000,
    };
    let mut scheduler = Scheduler::armed(0, 0, timing, 16).unwrap();
    scheduler
        .schedule_observation(
            1_000_000,
            Observation {
                delivery_delay_ns: 0,
                projection_delay_ns: 0,
                completion_delay_ns: 0,
                transport_delay_ns: 1000,
                outcome: Outcome::Accepted {
                    rate_steps_s: 1000,
                    gyro_origin_us: None,
                },
            },
        )
        .unwrap();
    for at in [1_000_000, 1_001_000, 2_000_999] {
        let (report, _) = scheduler
            .advance_drive(&mut drive, &model, &motor, at, limits(100_000))
            .unwrap();
        assert_eq!(report.step_edges, 0);
        assert!(report.termination.is_none());
    }
    assert_eq!(drive.rate_steps_s(), 1000.0);
    assert_eq!(scheduler.next_event_ns().unwrap(), Some(2_001_000));
    let (report, _) = scheduler
        .advance_drive(&mut drive, &model, &motor, 2_001_000, limits(100_000))
        .unwrap();
    assert_eq!(scheduler.fault(), Some(Fault::StaleEstimate));
    assert_eq!(drive.count(), 0);
    assert_eq!(drive.rate_steps_s(), 0.0);
    assert_eq!(report.step_edges, 0);
    assert_eq!(report.sample.motors.unwrap()[0].electromagnetic_nm, 0.0);
    scheduler
        .advance_drive(&mut drive, &model, &motor, 3_000_000, limits(100_000))
        .unwrap();
    assert_eq!(drive.count(), 0);
}

fn f1_reference_contact(y: V, mu: f64, guard: bool) -> (bool, bool, bool, bool) {
    let [_, theta, _, omega] = y;
    let [_, _, xdd, tdd] = reference_rhs(y, 1);
    let p = 0.15 * theta.sin();
    let z = 0.15 * theta.cos();
    let normal = 2.5 * 9.80665 - 2.0 * (p * tdd + z * omega * omega);
    let tangent = 2.5 * xdd + 2.0 * (z * tdd - p * omega * omega);
    let clearance = 0.05 - 0.04 * theta.sin().abs()
        + if theta.cos() >= 0.0 { 0.02 } else { 0.25 } * theta.cos();
    (
        normal <= 0.0,
        normal > 0.0 && tangent.abs() > mu * normal,
        clearance <= 0.0,
        guard && theta.abs() >= std::f64::consts::PI / 3.0,
    )
}

#[test]
fn m5_independent_contact_event_times_and_mirror() {
    for (mu, guard, expected) in [
        (0.05, true, (false, true, false, false)),
        (1.0, true, (false, false, false, true)),
        (1.0, false, (false, false, true, false)),
    ] {
        let mut params = f1();
        params.static_friction = q(mu);
        if !guard {
            params.pitch_guard_rad = None;
        }
        let model = Mechanics::new(params).unwrap();
        let initial = State {
            pitch_rad: 0.05,
            ..State::default()
        };
        // Independent fifth order integration through the first threshold.
        let reference_root = |step: u64| {
            let mut y = initial;
            for k in 1..=1_000_000_000 / step {
                let v = reference(y, 1, step, step);
                let flags = f1_reference_contact(v, mu, guard);
                if flags != (false, false, false, false) {
                    assert_eq!(flags, expected);
                    return k * step;
                }
                y = State {
                    position_m: v[0],
                    pitch_rad: v[1],
                    velocity_m_s: v[2],
                    pitch_rate_rad_s: v[3],
                };
            }
            panic!("reference event absent");
        };
        let coarse = reference_root(2_000);
        let fine = reference_root(500);
        assert!(coarse.abs_diff(fine) <= 2_000);
        let mut last_time = None;
        for sign in [-1.0, 1.0] {
            let run = advance(
                mechanical(&model),
                State {
                    pitch_rad: sign * 0.05,
                    ..State::default()
                },
                0,
                1_000_000_000,
                limits(100_000),
            )
            .unwrap();
            let stop = run.termination.unwrap();
            let flags = stop.contact.status;
            assert_eq!(
                (
                    flags.lost_normal_contact,
                    flags.exceeds_adhesion,
                    flags.body_contact,
                    flags.pitch_guard
                ),
                expected
            );
            assert!(
                stop.first_unsupported_ns.abs_diff(fine) <= 1_000,
                "mu={mu}, guard={guard}, reference={fine}, actual={}",
                stop.first_unsupported_ns
            );
            assert_eq!(stop.first_unsupported_ns, run.time_ns + 1);
            assert!(run.sample.mechanics.contact.status.is_supported());
            if expected.1 {
                near(
                    stop.contact.tangential_n.abs(),
                    stop.contact.adhesion_limit_n,
                    1e-4,
                );
            }
            if expected.2 {
                near(stop.contact.min_body_clearance_m, 0.0, 1e-5);
            }
            if expected.3 {
                near(run.state.pitch_rad.abs(), std::f64::consts::PI / 3.0, 1e-7);
            }
            if let Some(time) = last_time {
                assert_eq!(time, stop.first_unsupported_ns);
            }
            last_time = Some(stop.first_unsupported_ns);
            println!(
                "M5 mu={mu} guard={guard} sign={sign}: reference={fine} actual={}",
                stop.first_unsupported_ns
            );
        }
    }
}

#[test]
fn n2_hanging_pendulum_separate_contact_free_oracle() {
    use balance_sim::constraint::Mode;
    let mut params = f1();
    // Geometry probe at axle removes the upward body/guard constraints;
    // this is not a physical free-wheel, below-ground trajectory.
    params.pitch_guard_rad = None;
    params.body_vertices_m = vec![[q(0.0), q(0.0), q(0.0)]];
    let model = Mechanics::new(params).unwrap();
    let mode = Mode::Anchored {
        loads: Loads::default(),
    };
    let initial = State {
        pitch_rad: std::f64::consts::PI + 0.2,
        ..State::default()
    };
    let energy0 = mode.evaluate(&model, initial).unwrap().energy_j;
    let mut state = initial;
    let mut peak = 0.0_f64;
    for sec in 0..60_u64 {
        let run = advance(
            Plant::Constrained {
                model: &model,
                mode,
            },
            state,
            sec * 1_000_000_000,
            (sec + 1) * 1_000_000_000,
            limits(100_000),
        )
        .unwrap();
        assert!(run.termination.is_none());
        assert_eq!(run.state.position_m, 0.0);
        peak = peak.max((run.sample.energy_j - energy0).abs());
        state = run.state;
    }
    assert!(peak <= 1e-6, "energy drift={peak:e}");
    // Independent contact-free scalar velocity-Verlet, 10 us and 5 us.
    let oracle = |h: f64, count| {
        let beta = 2.0 * 9.80665 * 0.15 / 0.075;
        let mut angle = 0.2_f64;
        let mut rate = 0.0;
        for _ in 0..count {
            let half = rate - 0.5 * h * beta * angle.sin();
            angle += h * half;
            rate = half - 0.5 * h * beta * angle.sin();
        }
        (angle, rate)
    };
    let fine = oracle(5e-6, 12_000_000);
    let coarse = oracle(1e-5, 6_000_000);
    near(fine.0, coarse.0, 1e-6);
    near(fine.1, coarse.1, 1e-6);
    near(state.pitch_rad - std::f64::consts::PI, fine.0, 1e-6);
    near(state.pitch_rate_rad_s, fine.1, 1e-6);
    println!("N2 pendulum 60s: max sampled drift={peak:e} J");
}

#[test]
fn n1_nonsmooth_phase_and_speed_envelope_reference() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let plant = Plant::Steppers {
        model: &model,
        motors: [&motor; 2],
        commands: [Command {
            enabled: true,
            position_rad: -0.01,
            rate_rad_s: 0.0,
        }; 2],
        loads: ExternalLoads::default(),
        yaw: YawConstraint::None,
    };
    let end = 50_000_000;
    for speed in [0.2, 0.4, 0.6] {
        let initial = State {
            pitch_rad: 0.01,
            velocity_m_s: speed,
            ..State::default()
        };
        let coarse = reference(initial, 6, end, 2_500);
        let fine = reference(initial, 6, end, 1_250);
        assert!(difference(coarse, fine) <= 1e-8);
        let phase_class = |v: V| {
            let delta = 50.0 * (-0.01 - (20.0 * v[0] - v[1]));
            (
                delta.abs() > std::f64::consts::FRAC_PI_2,
                ((delta + std::f64::consts::PI) / std::f64::consts::TAU).floor() as i64,
            )
        };
        let mut y = initial;
        let mut previous = phase_class(as_vector(y));
        let mut expected = Vec::new();
        for n in 1..=end / 500 {
            let v = reference(y, 6, 500, 500);
            let current = phase_class(v);
            if current != previous {
                expected.push((n * 500, current));
                previous = current;
            }
            y = State {
                position_m: v[0],
                pitch_rad: v[1],
                velocity_m_s: v[2],
                pitch_rate_rad_s: v[3],
            };
        }
        assert!(!expected.is_empty());
        for h in [100_000, 50_000, 25_000, 12_500] {
            let report = advance(plant, initial, 0, end, limits(h)).unwrap();
            assert!(report.termination.is_none());
            let actual: Vec<_> = report
                .motor_events
                .iter()
                .filter_map(|event| {
                    let a = (event.before[0].warning, event.before[0].well as i64);
                    let b = (event.after[0].warning, event.after[0].well as i64);
                    (a != b).then_some((event.time_ns, b))
                })
                .collect();
            assert_eq!(actual.len(), expected.len(), "speed={speed}, h={h}");
            for (a, b) in actual.iter().zip(&expected) {
                assert_eq!(a.1, b.1);
                assert!(a.0.abs_diff(b.0) <= 1_000, "{a:?} {b:?}");
            }
            let error = difference(as_vector(report.state), fine);
            assert!(error <= 1e-6, "speed={speed}, h={h}, error={error:e}");
            println!(
                "N1 nonsmooth speed={speed} h={h}: error={error:e}, phase events={}",
                actual.len()
            );
        }
    }
}

#[test]
fn n1_refuses_unresolvable_multiwell_jump_inside_one_tick() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let plant = Plant::Steppers {
        model: &model,
        motors: [&motor; 2],
        commands: [Command::default(); 2],
        loads: ExternalLoads::default(),
        yaw: YawConstraint::None,
    };
    let initial = State {
        velocity_m_s: 1e9,
        ..State::default()
    };
    assert!(matches!(
        advance(plant, initial, 0, 1, limits(1)),
        Err(Error::UnresolvedEvent)
    ));
}

#[test]
fn ideal_torque_feasibility_boundary_is_bracketed_not_clipped() {
    use balance_sim::constraint::{Error as ConstraintError, Mode};
    let model = Mechanics::new(f1()).unwrap();
    let mut params = motor().parameters().clone();
    let curve = || {
        TorqueCurve::new(vec![
            Knot {
                speed_rad_s: q(0.0),
                torque_nm: q(0.3),
            },
            Knot {
                speed_rad_s: q(0.02),
                torque_nm: q(0.0),
            },
        ])
        .unwrap()
    };
    params.rotor_curve = curve();
    params.command_curve = curve();
    let motor = Motor::new(params).unwrap();
    let mode = Mode::Ideal {
        motor: &motor,
        enabled: true,
        rate_rad_s: 0.0,
        acceleration_rad_s2: 1.0,
        slew_limit_rad_s2: 20.0,
        loads: ExternalLoads::default(),
    };
    let initial = State::default();
    let plant = Plant::Constrained {
        model: &model,
        mode,
    };
    // Independent scalar reduced equation, eliminate reaction torque.
    let derivative = |theta: f64, omega: f64| {
        let b = 0.3 * theta.cos();
        let hx = 0.3 * theta.sin() * omega * omega;
        let ht = 2.941995 * theta.sin();
        let tdd = (0.05 * hx + ht - 0.05 * (2.9 * 0.05 + b))
            / (2.9 * 0.05_f64.powi(2) + 2.0 * b * 0.05 + 0.075);
        let torque = 0.05 * (2.9 * 0.05 * (tdd + 1.0) + b * tdd - hx) / 2.0;
        (tdd, torque)
    };
    let mut theta = 0.0;
    let mut omega = 0.0;
    let h = 2.5e-7;
    let mut root = None;
    for n in 1..=80_000_u64 {
        // Heun independent low-step reference.
        let (a, _) = derivative(theta, omega);
        let (b, _) = derivative(theta + h * omega, omega + h * a);
        theta += h * (omega + h * a / 2.0);
        omega += h * (a + b) / 2.0;
        let (_, torque) = derivative(theta, omega);
        let rate = n as f64 * h;
        if torque.abs() > 0.3 * (1.0 - rate / 0.02) {
            root = Some(n * 250);
            break;
        }
    }
    let root = root.expect("reference feasibility boundary");
    let err = advance(plant, initial, 0, 30_000_000, limits(100_000)).unwrap_err();
    let Error::ConstraintEvent {
        last_supported_ns,
        first_infeasible_ns,
        error:
            ConstraintError::IncompatibleTorque {
                required_nm,
                available_nm,
            },
    } = err
    else {
        panic!("unexpected failure: {err:?}");
    };
    assert_eq!(last_supported_ns + 1, first_infeasible_ns);
    assert!(
        first_infeasible_ns.abs_diff(root) <= 1000,
        "root={root}, actual={first_infeasible_ns}"
    );
    assert!(required_nm.abs() > available_nm);
    let supported = advance(plant, initial, 0, last_supported_ns, limits(100_000)).unwrap();
    assert!(supported.termination.is_none());
    println!("ideal constraint root: actual={first_infeasible_ns}, reference={root}");
}

#[test]
fn high_rate_step_stress_executes_exact_edges_and_reports_loss() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    for sign in [-1, 1] {
        let mut drive =
            balance_sim::drive::Drive::synchronized(&model, &motor, State::default(), 0, 15_000)
                .unwrap();
        assert!(!drive.authorize(true, sign * 15_000).unwrap());
        let run = drive
            .advance_to(
                &model,
                &motor,
                3_000_000,
                ExternalLoads::default(),
                limits(100_000),
            )
            .unwrap();
        assert!(run.termination.is_none());
        assert_eq!(run.step_edges, 45);
        assert_eq!(drive.count(), i64::from(sign) * 45);
        assert!(drive.synchronism().slipped());
        assert_eq!(
            drive.synchronism().crossings(),
            if sign > 0 { [1, 0] } else { [0, 1] }
        );
    }
}

#[test]
fn m5_r2_archived_grazing_contacts_and_coarse_request() {
    use balance_sim::motor::Passive;
    let mut parameters = motor().parameters().clone();
    parameters.passive = Some(Passive {
        detent_nm: q(0.03),
        friction_nm: q(0.005),
        phase_rad: q(0.0),
        smoothing_rad_s: q(0.01),
    });
    let motor = Motor::new(parameters).unwrap();
    // Exact independent archive initial conditions A, C, D and the residual
    // case E from piste_rasant2.out. Independent DOP853 roots are recorded
    // by scripts/sim04-r2-oracle.py.
    let cases = [
        (
            "A",
            false,
            0.12901890216152695,
            [
                -0.0014630601898446233,
                0.0823679701969874,
                -0.2547253880803886,
                -1.9538542115641997,
            ],
            -0.15062733846409398,
            1_980_000,
            1_693_965_u64,
        ),
        (
            "C",
            false,
            0.047973413397563676,
            [
                -0.0032243372492486585,
                -0.034414073465391694,
                -1.35708871172234,
                1.9514864287299778,
            ],
            0.007253736138479704,
            588_000,
            313_379,
        ),
        (
            "D",
            true,
            0.16195391376591176,
            [
                -0.006157630770201043,
                -0.03021207003906238,
                -1.349126430489973,
                1.9300926288637053,
            ],
            0.007253736138479704,
            588_000,
            314_143,
        ),
        (
            "E",
            false,
            0.02108138008177928,
            [
                0.0005667898784366066,
                0.013290327212826605,
                0.22894158218247584,
                0.6843734707001942,
            ],
            0.040667443231117484,
            1_547_000,
            164_016,
        ),
    ];
    for (name, f2_fixture, mu, [x, theta, v, omega], phase, end, expected) in cases {
        let mut params = if f2_fixture { f2() } else { f1() };
        params.static_friction = q(mu);
        let model = Mechanics::new(params).unwrap();
        let plant = Plant::Steppers {
            model: &model,
            motors: [&motor; 2],
            commands: [Command {
                enabled: true,
                position_rad: phase,
                rate_rad_s: 0.0,
            }; 2],
            loads: ExternalLoads::default(),
            yaw: YawConstraint::None,
        };
        let initial = State {
            position_m: x,
            pitch_rad: theta,
            velocity_m_s: v,
            pitch_rate_rad_s: omega,
        };
        for step in [2_000_000, 1_000_000, 500_000, 100_000, 50_000, 10_000] {
            let result = advance(plant, initial, 0, end, limits(step)).unwrap();
            let stop = result
                .termination
                .unwrap_or_else(|| panic!("case {name}, step {step}: missed event"));
            assert!(stop.contact.status.exceeds_adhesion);
            assert!(result.sample.mechanics.contact.status.is_supported());
            assert_eq!(stop.first_unsupported_ns, result.time_ns + 1);
            let deviation = stop.first_unsupported_ns.abs_diff(expected);
            assert!(deviation <= 1_000, "{name}, step {step}: {deviation} ns");
            assert!(stop.contact.tangential_n.abs() - stop.contact.adhesion_limit_n <= 1e-4);
            println!(
                "M5 R2 {name} h={step}: root={} ns, trials={}",
                stop.first_unsupported_ns, result.trials
            );
        }
    }
}

#[test]
fn m5_r2_passive_step_limit_preserves_budget() {
    use balance_sim::motor::Passive;
    let model = Mechanics::new(f1()).unwrap();
    let mut parameters = motor().parameters().clone();
    parameters.passive = Some(Passive {
        detent_nm: q(0.03),
        friction_nm: q(0.005),
        phase_rad: q(0.0),
        smoothing_rad_s: q(0.01),
    });
    let motor = Motor::new(parameters).unwrap();
    let plant = Plant::Steppers {
        model: &model,
        motors: [&motor; 2],
        commands: [Command::default(); 2],
        loads: ExternalLoads::default(),
        yaw: YawConstraint::None,
    };
    let run = |h| advance(plant, State::default(), 0, 2_000_000, limits(h)).unwrap();
    let default = run(100_000);
    let coarse = run(2_000_000);
    assert_eq!(coarse.state, default.state);
    assert_eq!(coarse.accepted_steps, 20);
    assert_eq!(coarse.trials, 60);
    assert!(matches!(
        advance(
            plant,
            State::default(),
            0,
            2_000_000,
            Limits {
                max_step_ns: 2_000_000,
                max_trials: 59,
            },
        ),
        Err(Error::TrialBudget)
    ));
}

#[test]
fn r2_jam_monitor_rejects_gaps_and_rolls_back_on_error() {
    use balance_sim::constraint::{JamMonitor, Mode};
    use balance_sim::integrator::advance_monitored_jam;
    let model = Mechanics::new(f1()).unwrap();
    let motor = motor();
    let plant = Plant::Constrained {
        model: &model,
        mode: Mode::Jam {
            motor: &motor,
            command: Command {
                enabled: true,
                position_rad: 0.0,
                rate_rad_s: 5.0,
            },
            loads: ExternalLoads::default(),
        },
    };
    let mut monitor = JamMonitor::new(0);
    let before = monitor;
    assert!(matches!(
        advance_monitored_jam(plant, State::default(), 1, 10, limits(100), &mut monitor),
        Err(Error::TimeRegression)
    ));
    assert_eq!(monitor, before);
    assert!(matches!(
        advance_monitored_jam(
            plant,
            State::default(),
            0,
            1_000_000,
            Limits {
                max_step_ns: 100_000,
                max_trials: 1,
            },
            &mut monitor,
        ),
        Err(Error::TrialBudget)
    ));
    assert_eq!(monitor, before);
}

#[test]
fn m5_r3_f2_f6_without_passive_detects_grazing_at_every_requested_step() {
    // Exact R2 independent archive reproduction. DOP853 oracle in
    // scripts/sim04-r2-oracle.py confirms the first unsupported tick.
    let mut params = f2();
    params.static_friction = q(0.336688523307714);
    let model = Mechanics::new(params).unwrap();
    let motor = motor();
    assert!(motor.parameters().passive.is_none());
    let plant = Plant::Steppers {
        model: &model,
        motors: [&motor; 2],
        commands: [Command {
            enabled: true,
            position_rad: 0.00738313364145235,
            rate_rad_s: 0.0,
        }; 2],
        loads: ExternalLoads::default(),
        yaw: YawConstraint::None,
    };
    let initial = State {
        position_m: -0.00011371849565336332,
        pitch_rad: 0.004510854442045919,
        velocity_m_s: -0.012129208596989625,
        pitch_rate_rad_s: 2.369804043968621,
    };
    let run = |h| advance(plant, initial, 0, 2_241_000, limits(h)).unwrap();
    let default = run(100_000);
    for h in [
        2_000_000, 1_500_000, 1_000_000, 500_000, 200_000, 100_000, 10_000, 1_000,
    ] {
        let result = run(h);
        let stop = result
            .termination
            .unwrap_or_else(|| panic!("F2/F6 h={h}: missed grazing event"));
        assert!(stop.contact.status.exceeds_adhesion);
        assert!(result.sample.mechanics.contact.status.is_supported());
        assert_eq!(stop.first_unsupported_ns, result.time_ns + 1);
        assert!(stop.first_unsupported_ns.abs_diff(1_175_391) <= 1_000);
        assert!(stop.contact.tangential_n.abs() - stop.contact.adhesion_limit_n <= 1e-4);
        if h >= 100_000 {
            assert_eq!(result.state, default.state);
            assert_eq!(result.trials, default.trials);
            assert_eq!(result.accepted_steps, default.accepted_steps);
            assert_eq!(result.termination, default.termination);
        }
        println!(
            "M5 R3 F2/F6 h={h}: root={} ns, trials={}",
            stop.first_unsupported_ns, result.trials
        );
    }
}
