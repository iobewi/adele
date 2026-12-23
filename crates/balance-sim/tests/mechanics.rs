use balance_sim::mechanics::{
    Error, Loads, Mechanics, Mounting, MountingProvenance, Parameters, Provenance, Quantity, State,
};

fn q(value: f64) -> Quantity {
    Quantity::synthetic(value)
}

fn f1() -> Parameters {
    let mut vertices = Vec::new();
    for x in [-0.04, 0.04] {
        for y in [-0.1, 0.1] {
            for z in [0.02, 0.25] {
                vertices.push([q(x), q(y), q(z)]);
            }
        }
    }
    Parameters {
        body_mass_kg: q(2.0),
        wheel_mass_kg: q(0.5),
        wheel_inertia_kg_m2: q(0.001),
        body_inertia_com_kg_m2: q(0.03),
        com_forward_m: q(0.0),
        com_height_m: q(0.15),
        wheel_radius_m: q(0.05),
        track_width_m: q(0.25),
        gravity_m_s2: q(9.80665),
        translation_damping_n_s_m: q(0.0),
        pitch_damping_nm_s_rad: q(0.0),
        relative_damping_nm_s_rad: q(0.0),
        rolling_resistance_n: q(0.0),
        rolling_smoothing_m_s: q(0.01),
        static_friction: q(1.0),
        imu_offset_m: [q(0.0), q(0.0), q(0.1)],
        imu_mounting: Mounting {
            sensor_axes_in_body: [1, 2, 3],
            provenance: MountingProvenance::Synthetic,
        },
        body_vertices_m: vertices,
        pitch_guard_rad: Some(q(std::f64::consts::PI / 3.0)),
    }
}

fn f2() -> Parameters {
    let mut p = f1();
    p.com_forward_m = q(0.02);
    p.translation_damping_n_s_m = q(0.2);
    p.pitch_damping_nm_s_rad = q(0.01);
    p.relative_damping_nm_s_rad = q(0.005);
    p.rolling_resistance_n = q(0.1);
    p
}

fn near(actual: f64, expected: f64, tolerance: f64) {
    assert!(
        (actual - expected).abs() <= tolerance,
        "actual={actual:.16e}, expected={expected:.16e}, tolerance={tolerance:.3e}"
    );
}

#[test]
fn m1_upright_equilibrium() {
    let model = Mechanics::new(f1()).unwrap();
    let result = model
        .validate_initial(State::default(), Loads::default())
        .unwrap();
    near(result.axle_acceleration_m_s2, 0.0, 1e-12);
    near(result.pitch_acceleration_rad_s2, 0.0, 1e-12);
    near(result.contact.normal_n, 2.5 * 9.80665, 1e-12);
    near(result.contact.tangential_n, 0.0, 1e-12);
    near(result.mass.a_kg, 2.9, 1e-12);
    near(result.mass.b_kg_m, 0.3, 1e-12);
    near(result.mass.c_kg_m2, 0.075, 1e-12);
}

#[test]
fn m1_uniform_translation_algebraic_only() {
    let model = Mechanics::new(f1()).unwrap();
    // Exact analytic constant-velocity solution evaluated over 1 s.
    // No numerical integrator is exercised here (SIM-04).
    for step in 0..=100 {
        let t = f64::from(step) / 100.0;
        let state = State {
            position_m: 0.1 * t,
            velocity_m_s: 0.1,
            ..State::default()
        };
        let result = model.validate_initial(state, Loads::default()).unwrap();
        near(result.axle_acceleration_m_s2, 0.0, 1e-12);
        near(result.pitch_acceleration_rad_s2, 0.0, 1e-12);
        near(result.wheel_rate_rad_s, 2.0, 1e-10);
        near(result.wheel_angle_rad, 2.0 * t, 1e-10);
        near(result.rotor_angle_rad, result.wheel_angle_rad, 1e-10);
        near(result.generalized_momentum_kg_m_s, 0.29, 1e-10);
        near(result.power_w, 0.0, 1e-12);
    }
}

#[test]
fn m1_displaced_equilibrium() {
    let model = Mechanics::new(f2()).unwrap();
    let state = State {
        pitch_rad: -0.02_f64.atan2(0.15),
        ..State::default()
    };
    let result = model.validate_initial(state, Loads::default()).unwrap();
    near(result.axle_acceleration_m_s2, 0.0, 1e-12);
    near(result.pitch_acceleration_rad_s2, 0.0, 1e-12);
    assert!(result.com_relative_m[1] > 0.0);
    // The displaced body is not in gravitational equilibrium at pitch zero.
    let upright = model.evaluate(State::default(), Loads::default()).unwrap();
    assert!(upright.pitch_acceleration_rad_s2 > 0.0);
}

/// Deterministic SplitMix64 stream, sampled using its upper 53 bits.
fn sample(seed: &mut u64, extent: f64) -> f64 {
    *seed = seed.wrapping_add(0x9e3779b97f4a7c15);
    let mut z = *seed;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
    z ^= z >> 31;
    let unit = (z >> 11) as f64 / 9_007_199_254_740_992.0;
    (2.0 * unit - 1.0) * extent
}

fn residual(lhs: f64, rhs: f64) -> f64 {
    let scale = 1.0_f64.max(lhs.abs()).max(rhs.abs());
    let relative = (lhs - rhs).abs() / scale;
    assert!(relative <= 1e-10, "Newton-Euler residual {relative:e}");
    relative
}

#[test]
fn m2_seeded_newton_euler_body_and_wheels() {
    let mut seed = 0x5349_4d30_325f_4d32;
    let mut max_residual = 0.0_f64;
    for params in [f1(), f2()] {
        let model = Mechanics::new(params.clone()).unwrap();
        let m = params.body_mass_kg.value;
        let mw = params.wheel_mass_kg.value;
        let i = params.body_inertia_com_kg_m2.value;
        let jw = params.wheel_inertia_kg_m2.value;
        let r = params.wheel_radius_m.value;
        let g = params.gravity_m_s2.value;
        for _ in 0..10_000 {
            let state = State {
                position_m: sample(&mut seed, 1.0),
                pitch_rad: sample(&mut seed, 0.9),
                velocity_m_s: sample(&mut seed, 0.5),
                pitch_rate_rad_s: sample(&mut seed, 4.0),
            };
            let loads = Loads {
                motor_torque_nm: sample(&mut seed, 0.6),
                axle_force_n: sample(&mut seed, 0.5),
                body_moment_nm: sample(&mut seed, 0.1),
            };
            let result = model.evaluate(state, loads).unwrap();
            let theta = state.pitch_rad;
            let v = state.velocity_m_s;
            let omega = state.pitch_rate_rad_s;
            let xdd = result.axle_acceleration_m_s2;
            let tdd = result.pitch_acceleration_rad_s2;
            let a = params.com_forward_m.value;
            let l = params.com_height_m.value;
            let p = a * theta.cos() + l * theta.sin();
            let z = l * theta.cos() - a * theta.sin();
            let h = result.contact.tangential_n;
            let n = result.contact.normal_n;

            // Independent body/wheel force balance. Reconstruct axle reactions
            // from wheel translation; do not solve the production mass matrix.
            let rx = h + loads.axle_force_n - mw * xdd;
            let rz = n - mw * g;
            let qx = -params.translation_damping_n_s_m.value * v
                - params.rolling_resistance_n.value
                    * (v / params.rolling_smoothing_m_s.value).tanh();
            let qtheta = -params.pitch_damping_nm_s_rad.value * omega;
            let tau =
                loads.motor_torque_nm - params.relative_damping_nm_s_rad.value * (v / r - omega);
            for check in [
                residual(m * (xdd + z * tdd - p * omega * omega), rx),
                residual(m * (-p * tdd - z * omega * omega), rz - m * g),
                residual(
                    i * tdd,
                    -z * rx + p * rz - tau + qtheta + loads.body_moment_nm,
                ),
                residual(jw * xdd / r, tau - r * h + r * qx),
            ] {
                max_residual = max_residual.max(check);
            }

            // Direct physical kinetic energy (body COM and absolute wheels).
            let com_vx = v + z * omega;
            let com_vz = -p * omega;
            let energy = 0.5 * m * (com_vx * com_vx + com_vz * com_vz)
                + 0.5 * i * omega * omega
                + 0.5 * mw * v * v
                + 0.5 * jw * (v / r) * (v / r);
            near(result.kinetic_j, energy, 1e-10 * energy.abs().max(1.0));
            near(result.mass.a_kg, m + mw + jw / (r * r), 1e-12);
            near(result.mass.b_kg_m, m * z, 1e-12);
            near(result.mass.c_kg_m2, i + m * (a * a + l * l), 1e-12);
            assert!(
                result.mass.a_kg * result.mass.c_kg_m2 - result.mass.b_kg_m * result.mass.b_kg_m
                    > 0.0
            );
            near(result.com_acceleration_m_s2[0], rx / m, 1e-10);
            near(result.com_acceleration_m_s2[1], rz / m - g, 1e-10);
        }
    }
    eprintln!("M2: 20,000 states, max scaled Newton-Euler residual {max_residual:e}");
}

#[test]
fn positive_torque_has_reaction_and_unforced_pitch_is_unstable() {
    let model = Mechanics::new(f1()).unwrap();
    let forward = model
        .evaluate(
            State::default(),
            Loads {
                motor_torque_nm: 0.1,
                ..Loads::default()
            },
        )
        .unwrap();
    assert!(forward.axle_acceleration_m_s2 > 0.0);
    assert!(forward.pitch_acceleration_rad_s2 < 0.0);
    for angle in [-1e-5_f64, 1e-5] {
        let result = model
            .evaluate(
                State {
                    pitch_rad: angle,
                    ..State::default()
                },
                Loads::default(),
            )
            .unwrap();
        assert!(result.pitch_acceleration_rad_s2 * angle > 0.0);
        let lambda2 = 2.9 * 2.0 * 9.80665 * 0.15 / (2.9 * 0.075 - 0.3 * 0.3);
        near(result.pitch_acceleration_rad_s2 / angle, lambda2, 1e-7);
    }
}

#[test]
fn contact_reports_unsupported_algebraic_state() {
    let mut params = f1();
    params.static_friction = q(0.0);
    let model = Mechanics::new(params).unwrap();
    let loads = Loads {
        motor_torque_nm: 0.1,
        ..Loads::default()
    };
    let eval = model.evaluate(State::default(), loads).unwrap();
    assert!(eval.contact.status.exceeds_adhesion);
    assert!(!eval.contact.status.is_supported());
    assert_eq!(
        model.validate_initial(State::default(), loads),
        Err(Error::UnsupportedInitialState(eval.contact.status))
    );

    let model = Mechanics::new(f1()).unwrap();
    let state = State {
        pitch_rad: std::f64::consts::PI,
        ..State::default()
    };
    let eval = model.evaluate(state, Loads::default()).unwrap();
    assert!(eval.contact.status.body_contact && eval.contact.status.pitch_guard);
    let state = State {
        pitch_rate_rad_s: 100.0,
        ..State::default()
    };
    let eval = model.evaluate(state, Loads::default()).unwrap();
    assert!(eval.contact.status.lost_normal_contact);
    assert!(!eval.contact.status.exceeds_adhesion);
    assert!(!eval.contact.status.is_supported());
}

type Field = fn(&mut Parameters) -> &mut Quantity;

#[test]
fn rejects_invalid_parameters_and_provenance() {
    let positive_fields: [Field; 9] = [
        |p| &mut p.body_mass_kg,
        |p| &mut p.wheel_mass_kg,
        |p| &mut p.wheel_inertia_kg_m2,
        |p| &mut p.body_inertia_com_kg_m2,
        |p| &mut p.com_height_m,
        |p| &mut p.wheel_radius_m,
        |p| &mut p.track_width_m,
        |p| &mut p.gravity_m_s2,
        |p| &mut p.rolling_smoothing_m_s,
    ];
    for field in positive_fields {
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut params = f1();
            *field(&mut params) = q(value);
            assert!(matches!(
                Mechanics::new(params),
                Err(Error::InvalidParameter(_))
            ));
        }
    }
    let nonnegative_fields: [Field; 5] = [
        |p| &mut p.translation_damping_n_s_m,
        |p| &mut p.pitch_damping_nm_s_rad,
        |p| &mut p.relative_damping_nm_s_rad,
        |p| &mut p.rolling_resistance_n,
        |p| &mut p.static_friction,
    ];
    for field in nonnegative_fields {
        for value in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut params = f1();
            *field(&mut params) = q(value);
            assert!(matches!(
                Mechanics::new(params),
                Err(Error::InvalidParameter(_))
            ));
        }
    }
    for (lower, upper) in [(3.0, 4.0), (3.0, 1.0), (f64::NAN, 4.0)] {
        let mut params = f1();
        params.body_mass_kg.provenance = Provenance::AssumedInterval { lower, upper };
        assert!(matches!(
            Mechanics::new(params),
            Err(Error::InvalidParameter(_))
        ));
    }
    let mut params = f1();
    params.body_mass_kg.provenance = Provenance::AssumedInterval {
        lower: 1.0,
        upper: 3.0,
    };
    assert!(Mechanics::new(params).is_ok());

    let mut params = f1();
    params.body_vertices_m.clear();
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidGeometry)
    ));
    let mut params = f1();
    params.body_vertices_m[0][0] = q(f64::NAN);
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidParameter(_))
    ));
    let mut params = f1();
    params.imu_offset_m[1] = q(f64::INFINITY);
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidParameter(_))
    ));
    let mut params = f1();
    params.com_forward_m = q(f64::NAN);
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidParameter(_))
    ));
    let mut params = f1();
    params.pitch_guard_rad = Some(q(4.0));
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidParameter(_))
    ));
}

#[test]
fn rejects_invalid_mount_and_ill_conditioned_mass() {
    for axes in [[1, 2, -3], [1, 1, 3], [0, 2, 3], [i8::MIN, 2, 3]] {
        let mut params = f1();
        params.imu_mounting.sensor_axes_in_body = axes;
        assert!(matches!(
            Mechanics::new(params),
            Err(Error::InvalidMounting)
        ));
    }
    let mut params = f1();
    params.imu_mounting.sensor_axes_in_body = [2, -1, 3];
    assert!(Mechanics::new(params).is_ok());
    let mut params = f1();
    params.wheel_mass_kg = q(1e-12);
    params.wheel_inertia_kg_m2 = q(1e-16);
    params.body_inertia_com_kg_m2 = q(1e-16);
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::IllConditionedMassMatrix)
    ));
    let mut params = f1();
    params.wheel_radius_m = q(f64::MIN_POSITIVE);
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::IllConditionedMassMatrix)
    ));
}

#[test]
fn rejects_nonfinite_state_loads_and_runtime_overflow() {
    let model = Mechanics::new(f1()).unwrap();
    for state in [
        State {
            position_m: f64::NAN,
            ..State::default()
        },
        State {
            pitch_rad: f64::INFINITY,
            ..State::default()
        },
        State {
            velocity_m_s: f64::NEG_INFINITY,
            ..State::default()
        },
        State {
            pitch_rate_rad_s: f64::NAN,
            ..State::default()
        },
    ] {
        assert_eq!(
            model.evaluate(state, Loads::default()),
            Err(Error::NonfiniteState)
        );
    }
    for loads in [
        Loads {
            motor_torque_nm: f64::NAN,
            ..Loads::default()
        },
        Loads {
            axle_force_n: f64::INFINITY,
            ..Loads::default()
        },
        Loads {
            body_moment_nm: f64::NEG_INFINITY,
            ..Loads::default()
        },
    ] {
        assert_eq!(
            model.evaluate(State::default(), loads),
            Err(Error::NonfiniteLoads)
        );
    }
    let state = State {
        pitch_rate_rad_s: f64::MAX,
        ..State::default()
    };
    assert_eq!(
        model.evaluate(state, Loads::default()),
        Err(Error::NonfiniteCalculation)
    );
}

#[test]
fn interval_bounds_obey_physical_domain() {
    let mut params = f1();
    params.body_mass_kg.provenance = Provenance::AssumedInterval {
        lower: -1.0,
        upper: 3.0,
    };
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidParameter("body mass"))
    ));
    let mut params = f1();
    params.static_friction.provenance = Provenance::AssumedInterval {
        lower: -0.1,
        upper: 2.0,
    };
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidParameter("friction"))
    ));
    let mut params = f1();
    params.pitch_guard_rad.as_mut().unwrap().provenance = Provenance::AssumedInterval {
        lower: 0.1,
        upper: 4.0,
    };
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidParameter("pitch guard"))
    ));
    let mut params = f1();
    params.body_vertices_m = vec![[q(f64::MAX), q(0.0), q(f64::MAX)]];
    assert!(matches!(
        Mechanics::new(params),
        Err(Error::InvalidGeometry)
    ));
}

#[test]
fn point_envelope_is_explicitly_a_contact_probe() {
    let mut params = f1();
    params.body_vertices_m = vec![[q(0.0), q(0.0), q(-0.06)]];
    let model = Mechanics::new(params).unwrap();
    assert!(matches!(
        model.validate_initial(State::default(), Loads::default()),
        Err(Error::UnsupportedInitialState(_))
    ));
}

#[test]
fn error_implements_standard_error() {
    let error: &dyn std::error::Error = &Error::InvalidParameter("body mass");
    assert_eq!(error.to_string(), "invalid parameter: body mass");
}

#[path = "mechanics/motor.rs"]
mod motor_cases;

#[path = "mechanics/time.rs"]
mod time_cases;

#[path = "mechanics/consolidation.rs"]
mod consolidation_cases;
