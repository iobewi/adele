use super::{f1, f2, near, q};
use balance_sim::mechanics::{Error, Loads, Mechanics, State};

#[test]
fn independent_energy_momentum_and_all_power_terms() {
    let model = Mechanics::new(f2()).unwrap();
    for sign in [-1.0, 1.0] {
        let theta = sign * 0.31;
        let v = sign * 0.17;
        let omega = sign * 0.67;
        let state = State {
            position_m: sign * 0.12,
            pitch_rad: theta,
            velocity_m_s: v,
            pitch_rate_rad_s: omega,
        };
        let loads = Loads {
            motor_torque_nm: sign * 0.11,
            axle_force_n: -sign * 0.13,
            body_moment_nm: sign * 0.021,
        };
        let p = model.evaluate(state, loads).unwrap();
        let z = 0.15 * theta.cos() - 0.02 * theta.sin();
        // Sum body COM, translational wheel, rotational wheel and body energies
        // separately rather than using the implementation mass-matrix expression.
        let com_vx = v + z * omega;
        let com_vz = -(0.02 * theta.cos() + 0.15 * theta.sin()) * omega;
        let kinetic = com_vx.powi(2)
            + com_vz.powi(2)
            + 0.25 * v * v
            + 0.0005 * (v / 0.05).powi(2)
            + 0.015 * omega * omega;
        let potential = 2.0 * 9.80665 * z;
        let rate = v / 0.05 - omega;
        let motor_power = loads.motor_torque_nm * rate;
        let losses =
            0.005 * rate * rate + 0.2 * v * v + 0.1 * v * (v / 0.01).tanh() + 0.01 * omega * omega;
        let external_power = loads.axle_force_n * v + loads.body_moment_nm * omega;
        near(p.kinetic_j, kinetic, 1e-12);
        near(p.potential_j, potential, 1e-12);
        near(p.energy_j, kinetic + potential, 1e-12);
        near(
            p.generalized_momentum_kg_m_s,
            2.0 * com_vx + 0.5 * v + 0.001 * v / 0.05_f64.powi(2),
            1e-12,
        );
        near(p.power_w, motor_power - losses + external_power, 1e-12);
        near(p.rotor_angle_rad, state.position_m / 0.05 - theta, 1e-12);
    }
}

#[test]
fn exact_contact_equalities_and_both_directions() {
    let mut params = f1();
    params.static_friction = q(0.0);
    params.pitch_guard_rad = Some(q(0.25));
    let model = Mechanics::new(params).unwrap();
    let at = model
        .evaluate(State::default(), Loads::default())
        .unwrap()
        .contact;
    assert_eq!(at.tangential_n, at.adhesion_limit_n);
    assert!(!at.status.exceeds_adhesion);
    for sign in [-1.0, 1.0] {
        let point = model
            .evaluate(
                State::default(),
                Loads {
                    motor_torque_nm: sign * 0.1,
                    ..Loads::default()
                },
            )
            .unwrap()
            .contact;
        assert!(point.status.exceeds_adhesion);
        let at = model
            .evaluate(
                State {
                    pitch_rad: sign * 0.25,
                    ..State::default()
                },
                Loads::default(),
            )
            .unwrap();
        assert!(at.contact.status.pitch_guard);
        let below = model
            .evaluate(
                State {
                    pitch_rad: sign * 0.249999,
                    ..State::default()
                },
                Loads::default(),
            )
            .unwrap();
        assert!(!below.contact.status.pitch_guard);
    }
    // Binary-exact normal zero: total weight=4, centripetal force=4.
    let mut params = f1();
    params.wheel_mass_kg = q(2.0);
    params.wheel_radius_m = q(0.5);
    params.com_height_m = q(0.5);
    params.gravity_m_s2 = q(1.0);
    let model = Mechanics::new(params).unwrap();
    for (rate, lost) in [(1.999999, false), (2.0, true), (2.000001, true)] {
        let contact = model
            .evaluate(
                State {
                    pitch_rate_rad_s: rate,
                    ..State::default()
                },
                Loads::default(),
            )
            .unwrap()
            .contact;
        assert_eq!(contact.status.lost_normal_contact, lost);
        if rate == 2.0 {
            assert_eq!(contact.normal_n, 0.0);
            assert!(!contact.status.exceeds_adhesion);
        }
    }
    let mut params = f1();
    params.body_vertices_m = vec![[q(0.0), q(0.0), q(-0.05)]];
    let model = Mechanics::new(params).unwrap();
    let touch = model
        .evaluate(State::default(), Loads::default())
        .unwrap()
        .contact;
    assert_eq!(touch.min_body_clearance_m, 0.0);
    assert!(touch.status.body_contact);
}

#[test]
fn asymmetric_envelope_uses_signed_rotation() {
    let mut params = f1();
    params.body_vertices_m = vec![[q(0.1), q(0.0), q(0.02)], [q(-0.01), q(0.0), q(0.03)]];
    let model = Mechanics::new(params).unwrap();
    for theta in [-0.8_f64, 0.8] {
        let expected = [
            0.05 - 0.1 * theta.sin() + 0.02 * theta.cos(),
            0.05 + 0.01 * theta.sin() + 0.03 * theta.cos(),
        ]
        .into_iter()
        .fold(f64::INFINITY, f64::min);
        let contact = model
            .evaluate(
                State {
                    pitch_rad: theta,
                    ..State::default()
                },
                Loads::default(),
            )
            .unwrap()
            .contact;
        near(contact.min_body_clearance_m, expected, 1e-14);
        assert_eq!(contact.status.body_contact, theta > 0.0);
    }
}

#[test]
fn residual_refusal_and_nonfinite_final_coordinate_are_distinct() {
    let mut params = f1();
    params.wheel_mass_kg = q(2e-8);
    params.wheel_inertia_kg_m2 = q(1e-12);
    params.body_inertia_com_kg_m2 = q(1e-10);
    let model = Mechanics::new(params).unwrap();
    // Determinant ~1.24e-8 admits construction, but the scaled solve
    // residual for this force/moment pair is orders above 1e-10.
    assert_eq!(
        model.evaluate(
            State::default(),
            Loads {
                axle_force_n: 1.0,
                body_moment_nm: -1.0,
                ..Loads::default()
            }
        ),
        Err(Error::ExcessiveSolveResidual)
    );
    let model = Mechanics::new(f1()).unwrap();
    assert_eq!(
        model.evaluate(
            State {
                position_m: f64::MAX,
                ..State::default()
            },
            Loads::default()
        ),
        Err(Error::NonfiniteCalculation)
    );
}
