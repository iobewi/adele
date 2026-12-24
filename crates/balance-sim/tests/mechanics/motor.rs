use super::{f1, near, q};
use balance_sim::mechanics::{Loads, Mechanics, State};
use balance_sim::motor::{
    evaluate_pair, Command, ElectricalConfiguration, Error, ExternalLoads, Knot, Motor, Parameters,
    Passive, TorqueCurve, YawConstraint,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn curve(knots: &[(f64, f64)]) -> TorqueCurve {
    TorqueCurve::new(
        knots
            .iter()
            .map(|&(speed, torque)| Knot {
                speed_rad_s: q(speed),
                torque_nm: q(torque),
            })
            .collect(),
    )
    .unwrap()
}

fn parameters() -> Parameters {
    Parameters {
        full_steps: 200,
        microsteps: 16,
        electrical: ElectricalConfiguration {
            mode: "synthetic F6".into(),
            current_a: q(1.0),
            voltage_v: q(5.0),
        },
        rotor_curve: curve(&[(0.0, 0.3), (10.0, 0.15), (30.0, 0.0)]),
        command_curve: curve(&[(0.0, 0.3), (10.0, 0.15), (30.0, 0.0)]),
        field_damping_nm_s_rad: q(0.05),
        passive: None,
    }
}

fn command(position_rad: f64, rate_rad_s: f64) -> Command {
    Command {
        enabled: true,
        position_rad,
        rate_rad_s,
    }
}

#[test]
fn pulse_count_travel_reversal_hold_disable_and_resolution() {
    for microsteps in [1, 16, 256] {
        let mut p = parameters();
        p.microsteps = microsteps;
        let motor = Motor::new(p).unwrap();
        let mut phase = motor.synchronized_phase(0.125).unwrap();
        let mut count = 0_i64;
        for i in 0..100_000 {
            let direction = if i < 75_000 { 1 } else { -1 };
            phase.step(direction, true, f64::from(direction)).unwrap();
            count += i64::from(direction);
            assert_eq!(phase.count(), count);
            near(
                phase.position_rad(),
                0.125 + TAU * count as f64 / (200.0 * f64::from(microsteps)),
                1e-10,
            );
        }
        let held = phase;
        assert_eq!(phase.step(1, true, 0.0), Err(Error::InvalidCommand));
        assert_eq!(phase.step(-1, false, -1.0), Err(Error::InvalidCommand));
        assert_eq!(phase.step(-1, true, 1.0), Err(Error::InvalidCommand));
        assert_eq!(phase, held);
        assert_eq!(phase.command(false, 0.0).position_rad, held.position_rad());
    }
}

#[test]
fn equal_torque_plateaus_have_exact_constant_capacity() {
    let mut p = parameters();
    p.rotor_curve = curve(&[(0.0, 0.3), (30.0, 0.3)]);
    p.command_curve = p.rotor_curve.clone();
    let motor = Motor::new(p).unwrap();
    for i in 0..=1000 {
        let rate = 30.0 * f64::from(i) / 1000.0;
        let sample = motor.evaluate(command(0.0, -rate), 0.0, rate).unwrap();
        assert_eq!(sample.available_nm, 0.3);
    }
}

#[test]
fn nonfinite_command_and_rotor_inputs_are_invalid_commands() {
    let motor = Motor::new(parameters()).unwrap();
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (c, angle, rate) in [
            (command(value, 0.0), 0.0, 0.0),
            (command(0.0, value), 0.0, 0.0),
            (command(0.0, 0.0), value, 0.0),
            (command(0.0, 0.0), 0.0, value),
        ] {
            assert_eq!(motor.evaluate(c, angle, rate), Err(Error::InvalidCommand));
        }
    }
}

#[test]
fn pair_rejects_nonfinite_power_after_passive_correction() {
    let model = Mechanics::new(f1()).unwrap();
    let mut p = parameters();
    p.rotor_curve = curve(&[(0.0, 1e200), (1e200, 1e200)]);
    p.command_curve = p.rotor_curve.clone();
    p.field_damping_nm_s_rad = q(1e100);
    p.passive = Some(Passive {
        detent_nm: q(1e200),
        friction_nm: q(0.0),
        phase_rad: q(-FRAC_PI_2),
        smoothing_rad_s: q(1.0),
    });
    let motor = Motor::new(p).unwrap();
    assert_eq!(
        evaluate_pair(
            &model,
            [&motor; 2],
            State {
                velocity_m_s: 1e119,
                ..State::default()
            },
            [command(0.0, 0.0); 2],
            ExternalLoads::default(),
            YawConstraint::None,
        ),
        Err(Error::NonfiniteCalculation)
    );
}

#[test]
fn co_rotation_hold_and_disabled() {
    let motor = Motor::new(parameters()).unwrap();
    for speed in [0.0, 5.0, 10.0, 20.0, -5.0, -10.0, -20.0] {
        let sample = motor.evaluate(command(0.2, speed), 0.2, speed).unwrap();
        assert_eq!(sample.electromagnetic_nm, 0.0);
        near(sample.command_frequency_hz, 50.0 * speed.abs() / TAU, 1e-12);
    }
    for speed in [-1.0, 1.0] {
        let hold = motor.evaluate(command(0.0, 0.0), 0.0, speed).unwrap();
        near(hold.electromagnetic_nm, -0.05 * speed, 1e-12);
        let disabled = motor.evaluate(Command::default(), 0.1, speed).unwrap();
        assert_eq!(disabled.electromagnetic_nm, 0.0);
        assert_eq!(disabled.transmitted_nm, 0.0);
    }
}

#[test]
fn envelope_knots_distinct_curves_and_stalled_rotor() {
    let mut p = parameters();
    p.command_curve = curve(&[(0.0, 0.2), (10.0, 0.1), (30.0, 0.0)]);
    let motor = Motor::new(p).unwrap();
    for sign in [-1.0, 1.0] {
        for (rate, expected) in [
            (0.0, 0.2),
            (5.0, 0.15),
            (10.0, 0.1),
            (20.0, 0.05),
            (30.0, 0.0),
        ] {
            let s = motor
                .evaluate(command(sign * PI / 100.0, sign * rate), 0.0, 0.0)
                .unwrap();
            near(s.available_nm, expected, 1e-12);
            near(s.electromagnetic_nm, sign * expected, 1e-12);
            assert!(s.command_in_domain);
        }
        let s = motor.evaluate(command(0.0, sign * 31.0), 0.0, 0.0).unwrap();
        assert!(!s.command_in_domain);
        assert!(s.rotor_in_domain);
        assert_eq!(s.electromagnetic_nm, 0.0);
        let s = motor.evaluate(command(0.0, 0.0), 0.0, sign * 31.0).unwrap();
        assert!(!s.rotor_in_domain);
        assert!(s.command_in_domain);
        assert_eq!(s.electromagnetic_nm, 0.0);
    }
}

#[test]
fn phase_boundaries_no_implicit_resync() {
    let mut p = parameters();
    p.full_steps = 4;
    let motor = Motor::new(p).unwrap();
    let epsilon = 1e-12;
    for (delta, warning, well) in [
        (-PI - epsilon, true, -1.0),
        (-PI, true, 0.0),
        (-FRAC_PI_2 - epsilon, true, 0.0),
        (-FRAC_PI_2, false, 0.0),
        (0.0, false, 0.0),
        (FRAC_PI_2, false, 0.0),
        (FRAC_PI_2 + epsilon, true, 0.0),
        (PI - epsilon, true, 0.0),
        (PI, true, 1.0),
        (TAU, true, 1.0),
        (0.0, false, 0.0),
    ] {
        let result = motor.evaluate(command(delta, 0.0), 0.0, 0.0).unwrap();
        assert_eq!(result.phase.warning, warning);
        assert_eq!(result.phase.well, well);
        assert_eq!(result.phase.error_electrical_rad, delta);
    }
}

// Exact dyadic oracle for the supplied f64 phase, not a second floating
// division/modulo implementation. For |delta| >= PI and the accepted well
// domain, both significands and the aligned numerator fit in i128.
fn exact_well(delta: f64) -> f64 {
    if delta.abs() < PI {
        return 0.0;
    }
    let parts = |value: f64| {
        let bits = value.to_bits();
        let significand = i128::from((bits & ((1_u64 << 52) - 1)) | (1_u64 << 52));
        let exponent = ((bits >> 52) & 0x7ff) as i32;
        (significand, exponent)
    };
    let (numerator, exp_delta) = parts(delta.abs());
    let (denominator, exp_tau) = parts(TAU);
    let shift = exp_delta - exp_tau;
    let numerator = numerator << shift.max(0);
    let denominator = denominator << (-shift).max(0);
    let signed = if delta.is_sign_negative() {
        -numerator
    } else {
        numerator
    };
    (2 * signed + denominator).div_euclid(2 * denominator) as f64
}

#[test]
fn well_index_f6_stalled_rotor_long_signed_step_trains() {
    let motor = Motor::new(parameters()).unwrap();
    // 200 full steps, 16 microsteps and 50 electrical cycles give exactly
    // 64 pulses per electrical revolution. Check every sample, including
    // every crossing, against the exact represented phase.
    for direction in [-1, 1] {
        let mut phase = motor.synchronized_phase(0.0).unwrap();
        let mut previous = 0.0;
        let mut previous_expected = 0.0;
        let mut crossings = 0;
        let mut expected_crossings = 0;
        for pulse in 1..=100_000 {
            phase.step(direction, true, f64::from(direction)).unwrap();
            let sample = motor
                .evaluate(phase.command(true, f64::from(direction)), 0.0, 0.0)
                .unwrap();
            let delta = sample.phase.error_electrical_rad;
            let expected = exact_well(delta);
            assert_eq!(
                sample.phase.well, expected,
                "direction={direction}, pulse={pulse}"
            );
            if pulse % 64 == 0 {
                assert_eq!(
                    sample.phase.well,
                    f64::from(direction) * f64::from(pulse / 64)
                );
            }
            if sample.phase.well != previous {
                crossings += 1;
            }
            if expected != previous_expected {
                expected_crossings += 1;
            }
            previous = sample.phase.well;
            previous_expected = expected;
        }
        assert_eq!(crossings, expected_crossings);
        println!("F6 stalled rotor: direction={direction}, {crossings} well crossings");
    }
}

#[test]
fn well_index_centers_boundaries_and_large_representable_phases() {
    let mut p = parameters();
    p.full_steps = 4;
    let motor = Motor::new(p).unwrap();
    let check = |delta: f64| {
        let expected = exact_well(delta);
        let sample = motor.evaluate(command(delta, 0.0), 0.0, 0.0);
        if expected.abs() >= (1_u64 << 53) as f64 {
            assert_eq!(sample, Err(Error::NonfiniteCalculation));
        } else {
            assert_eq!(sample.unwrap().phase.well, expected, "delta={delta:.17e}");
        }
    };
    for cycle in -100_000..=100_000 {
        let center = f64::from(cycle) * TAU;
        for phase in [center - PI, center, center + PI] {
            for delta in [phase.next_down(), phase, phase.next_up()] {
                check(delta);
            }
        }
    }
    // Exercise the precision limits, not just small cycle counts. The
    // large-phase cases distinguish fused cancellation from ordinary
    // multiplication and subtraction.
    for cycle in [1_u64 << 40, 1 << 48, 1 << 51, 1 << 52, (1 << 53) - 2] {
        for offset in 0..64 {
            let center = (cycle - offset) as f64 * TAU;
            for sign in [-1.0, 1.0] {
                for phase in [center - PI, center, center + PI] {
                    let phase = sign * phase;
                    for delta in [phase.next_down(), phase, phase.next_up()] {
                        check(delta);
                    }
                }
            }
        }
    }
}

#[test]
#[allow(clippy::manual_clamp)] // Independent piecewise oracle, not the production clamp.
fn independent_torque_oracle_seeded_grid() {
    let motor = Motor::new(parameters()).unwrap();
    // Independent piecewise affine expressions for the fixed F6 fixture.
    fn capacity(speed: f64) -> f64 {
        let speed = speed.abs();
        if speed <= 10.0 {
            0.3 - 0.015 * speed
        } else if speed <= 30.0 {
            0.0075 * (30.0 - speed)
        } else {
            0.0
        }
    }
    let mut worst = 0.0_f64;
    for a in -20..=20 {
        for b in -20..=20 {
            for i in -4..=4 {
                let rotor_rate = f64::from(a) * 1.7;
                let field_rate = f64::from(b) * 1.7;
                let angle = f64::from(i) * 0.011;
                let result = motor
                    .evaluate(command(angle, field_rate), 0.0, rotor_rate)
                    .unwrap();
                let cap = capacity(rotor_rate).min(capacity(field_rate));
                let free = cap * (50.0 * angle).sin() + 0.05 * (field_rate - rotor_rate);
                let expected = if free > cap {
                    cap
                } else if free < -cap {
                    -cap
                } else {
                    free
                };
                worst = worst.max((result.electromagnetic_nm - expected).abs());
                near(result.available_nm, cap, 1e-12);
                near(result.electromagnetic_nm, expected, 1e-12);
                assert!(result.electromagnetic_nm.abs() <= result.available_nm + 1e-12);
            }
        }
    }
    println!("SIM-03 F6 oracle: 15129 cases, max torque error {worst:.16e} Nm");
}

#[test]
fn detent_energy_gradient_and_200_stable_wells() {
    let mut p = parameters();
    p.passive = Some(Passive {
        detent_nm: q(0.03),
        friction_nm: q(0.005),
        phase_rad: q(0.0),
        smoothing_rad_s: q(0.01),
    });
    let motor = Motor::new(p).unwrap();
    let sample = |phi, speed| motor.evaluate(Command::default(), phi, speed).unwrap();
    let h = 1e-7;
    let mut minima = 0;
    for i in 0..200 {
        let phi = TAU * f64::from(i) / 200.0;
        let center = sample(phi, 0.0);
        assert!(sample(phi - h, 0.0).detent_nm > 0.0);
        assert!(sample(phi + h, 0.0).detent_nm < 0.0);
        near(center.detent_energy_j, 0.0, 1e-12);
        minima += 1;
        let middle = phi + TAU / 800.0;
        let slope = (sample(middle + h, 0.0).detent_energy_j
            - sample(middle - h, 0.0).detent_energy_j)
            / (2.0 * h);
        near(sample(middle, 0.0).detent_nm, -slope, 1e-8);
        near(sample(middle, 0.0).detent_nm, -0.03, 1e-12);
        for speed in [-2.0, 0.0, 2.0] {
            let s = sample(middle, speed);
            assert_eq!(s.electromagnetic_nm, 0.0);
            assert!(s.friction_power_w <= 0.0);
            near(s.detent_nm + s.friction_nm, s.transmitted_nm, 1e-12);
        }
    }
    assert_eq!(minima, 200);
}

#[test]
fn coupled_reaction_power_and_relative_kinematics() {
    let model = Mechanics::new(f1()).unwrap();
    let motor = Motor::new(parameters()).unwrap();
    let state = State {
        position_m: 0.02,
        pitch_rad: 0.1,
        velocity_m_s: 0.05,
        pitch_rate_rad_s: 0.2,
    };
    let phi = 0.02 / 0.05 - 0.1;
    let rate = 0.05 / 0.05 - 0.2;
    let cmd = command(phi + PI / 100.0, rate);
    let sample = evaluate_pair(
        &model,
        [&motor, &motor],
        state,
        [cmd; 2],
        ExternalLoads::default(),
        YawConstraint::None,
    )
    .unwrap();
    let tau = 2.0 * (0.3 - 0.015 * rate);
    near(
        sample.wheels[0].phase.error_electrical_rad,
        FRAC_PI_2,
        1e-12,
    );
    near(sample.mechanics.rotor_angle_rad, phi, 1e-12);
    near(sample.mechanics.rotor_rate_rad_s, rate, 1e-12);
    let direct = model
        .evaluate(
            state,
            Loads {
                motor_torque_nm: tau,
                ..Loads::default()
            },
        )
        .unwrap();
    near(
        sample.mechanics.axle_acceleration_m_s2,
        direct.axle_acceleration_m_s2,
        1e-10,
    );
    near(
        sample.mechanics.pitch_acceleration_rad_s2,
        direct.pitch_acceleration_rad_s2,
        1e-10,
    );
    near(
        sample.power_w,
        tau * (state.velocity_m_s / 0.05) - tau * state.pitch_rate_rad_s,
        1e-10,
    );
    assert_eq!(
        evaluate_pair(
            &model,
            [&motor, &motor],
            state,
            [cmd, Command::default()],
            ExternalLoads::default(),
            YawConstraint::None,
        ),
        Err(Error::UnequalWheelTorque)
    );
}

#[test]
fn invalid_inputs_and_extreme_values_are_typed_errors() {
    let mut p = parameters();
    p.full_steps = 201;
    assert!(Motor::new(p).is_err());
    let mut p = parameters();
    p.microsteps = 0;
    assert!(Motor::new(p).is_err());
    let mut p = parameters();
    p.field_damping_nm_s_rad = q(-0.1);
    assert!(Motor::new(p).is_err());
    assert!(TorqueCurve::new(vec![]).is_err());
    assert!(TorqueCurve::new(vec![
        Knot {
            speed_rad_s: q(0.0),
            torque_nm: q(0.1),
        },
        Knot {
            speed_rad_s: q(0.0),
            torque_nm: q(0.2),
        },
    ])
    .is_err());
    let motor = Motor::new(parameters()).unwrap();
    assert!(motor.evaluate(command(f64::NAN, 0.0), 0.0, 0.0).is_err());
    assert!(motor
        .evaluate(command(f64::MAX, 0.0), -f64::MAX, 0.0)
        .is_err());
    assert!(motor
        .evaluate(Command::default(), 0.0, f64::INFINITY)
        .is_err());
}

#[test]
fn asymmetric_passive_pair_energy_work_and_yaw_oracle() {
    let mut left = parameters();
    left.passive = Some(Passive {
        detent_nm: q(0.03),
        friction_nm: q(0.005),
        phase_rad: q(0.13),
        smoothing_rad_s: q(0.04),
    });
    let mut right = parameters();
    right.passive = Some(Passive {
        detent_nm: q(0.02),
        friction_nm: q(0.008),
        phase_rad: q(-0.37),
        smoothing_rad_s: q(0.07),
    });
    let left = Motor::new(left).unwrap();
    let right = Motor::new(right).unwrap();
    let model = Mechanics::new(f1()).unwrap();
    for sign in [-1.0, 1.0] {
        let phi = sign * 0.017;
        let rate = sign * 0.023;
        let theta = 0.19;
        let omega = -0.07;
        let state = State {
            position_m: 0.05 * (phi + theta),
            pitch_rad: theta,
            velocity_m_s: 0.05 * (rate + omega),
            pitch_rate_rad_s: omega,
        };
        let commands = [
            command(phi + 0.008, sign * 0.2),
            Command {
                enabled: false,
                position_rad: phi,
                rate_rad_s: 0.0,
            },
        ];
        let external = ExternalLoads {
            axle_force_n: 0.3,
            body_moment_nm: -0.04,
        };
        let expected = [(0.03, 0.005, 0.13, 0.04), (0.02, 0.008, -0.37, 0.07)].map(
            |(td, tc, offset, smooth)| {
                let phase = 200.0 * phi + offset;
                (
                    -td * phase.sin(),
                    -tc * (rate / smooth).tanh(),
                    td * (1.0 - phase.cos()) / 200.0,
                )
            },
        );
        let cap = 0.3 - 0.015 * 0.2;
        let em = (cap * (0.4_f64).sin() - 0.05 * (rate - sign * 0.2)).clamp(-cap, cap);
        assert_eq!(
            evaluate_pair(
                &model,
                [&left, &right],
                state,
                commands,
                external,
                YawConstraint::None
            ),
            Err(Error::UnequalWheelTorque)
        );
        let result = evaluate_pair(
            &model,
            [&left, &right],
            state,
            commands,
            external,
            YawConstraint::ExternalIdeal,
        )
        .unwrap();
        for (i, wheel) in result.wheels.iter().enumerate() {
            let (detent, friction, energy) = expected[i];
            near(wheel.detent_nm, detent, 1e-12);
            near(wheel.friction_nm, friction, 1e-12);
            near(wheel.detent_energy_j, energy, 1e-12);
            near(wheel.friction_power_w, friction * rate, 1e-12);
            near(
                wheel.transmitted_nm,
                detent + friction + if i == 0 { em } else { 0.0 },
                1e-12,
            );
        }
        let torque = em + expected[0].0 + expected[0].1 + expected[1].0 + expected[1].1;
        let direct = model
            .evaluate(
                state,
                Loads {
                    motor_torque_nm: torque,
                    axle_force_n: external.axle_force_n,
                    body_moment_nm: external.body_moment_nm,
                },
            )
            .unwrap();
        near(
            result.mechanics.axle_acceleration_m_s2,
            direct.axle_acceleration_m_s2,
            1e-12,
        );
        near(
            result.mechanics.pitch_acceleration_rad_s2,
            direct.pitch_acceleration_rad_s2,
            1e-12,
        );
        near(
            result.energy_j,
            direct.energy_j + expected[0].2 + expected[1].2,
            1e-12,
        );
        near(
            result.power_w,
            (em + expected[0].1 + expected[1].1) * rate
                + external.axle_force_n * state.velocity_m_s
                + external.body_moment_nm * omega,
            1e-12,
        );
    }
}

#[test]
fn motor_disabled_rate_and_separate_numerical_refusals() {
    let motor = Motor::new(parameters()).unwrap();
    assert_eq!(
        motor.evaluate(
            Command {
                enabled: false,
                position_rad: 0.0,
                rate_rad_s: 1.0
            },
            0.0,
            0.0
        ),
        Err(Error::InvalidCommand)
    );
    assert_eq!(
        motor.synchronized_phase(f64::INFINITY),
        Err(Error::InvalidCommand)
    );
    let mut pulse = motor.synchronized_phase(1e20).unwrap();
    let prior = pulse;
    assert_eq!(pulse.step(1, true, 1.0), Err(Error::InvalidCommand));
    assert_eq!(pulse, prior);
    let mut pulse = motor.synchronized_phase(0.0).unwrap();
    assert_eq!(
        pulse.step(1, true, f64::INFINITY),
        Err(Error::InvalidCommand)
    );
    assert_eq!(pulse.step(0, true, 1.0), Err(Error::InvalidCommand));
    assert_eq!(pulse.step(2, true, 1.0), Err(Error::InvalidCommand));
    assert_eq!(pulse.count(), 0);
    assert_eq!(
        motor.evaluate(command(0.0, f64::MAX), 0.0, 0.0),
        Err(Error::NonfiniteCalculation)
    );
    let mut p = parameters();
    p.field_damping_nm_s_rad = q(f64::MAX);
    let huge = Motor::new(p).unwrap();
    assert_eq!(
        huge.evaluate(command(0.0, 2.0), 0.0, 0.0),
        Err(Error::NonfiniteCalculation)
    );
    let mut p = parameters();
    p.passive = Some(Passive {
        detent_nm: q(0.03),
        friction_nm: q(f64::MAX),
        phase_rad: q(0.0),
        smoothing_rad_s: q(0.01),
    });
    let huge = Motor::new(p).unwrap();
    assert_eq!(
        huge.evaluate(
            Command {
                enabled: false,
                position_rad: 1e307,
                rate_rad_s: 0.0
            },
            1e307,
            0.0
        ),
        Err(Error::NonfiniteCalculation)
    );
    assert_eq!(
        huge.evaluate(Command::default(), 0.0, 2.0),
        Err(Error::NonfiniteCalculation)
    );
    let mut p = parameters();
    p.electrical.mode = " ".to_owned();
    assert!(Motor::new(p).is_err());
    let mut p = parameters();
    p.electrical.voltage_v = q(0.0);
    assert!(Motor::new(p).is_err());
    assert!(TorqueCurve::new(vec![
        Knot {
            speed_rad_s: q(0.0),
            torque_nm: q(f64::NAN)
        },
        Knot {
            speed_rad_s: q(1.0),
            torque_nm: q(0.1)
        }
    ])
    .is_err());
}
