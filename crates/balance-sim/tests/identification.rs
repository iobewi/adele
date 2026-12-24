use balance_sim::closed_loop;
use balance_sim::constraint::Mode;
use balance_sim::identify::{self, Error, Fixture, Noise, Sample};
use balance_sim::integrator::{self, Limits, Plant};
use balance_sim::mechanics::{Loads, Mechanics, Quantity, State};
use balance_sim::sensor::{self, Kinematics};

fn times() -> Vec<u64> {
    (0..=20).map(|k| k * 10_000_000).collect()
}

fn fixture(angle: f64) -> Fixture {
    Fixture {
        gravity: 9.80665,
        offset_x_m: 0.0,
        offset_z_m: 0.1,
        initial_pitch_rad: angle,
        anchored_gravity_only: true,
    }
}

fn observe(model: &Mechanics, plant: Plant<'_>, angle: f64) -> Vec<Sample> {
    let mut state = State {
        pitch_rad: angle,
        ..State::default()
    };
    let mut at = 0;
    times()
        .into_iter()
        .map(|t| {
            let p = integrator::advance(plant, state, at, t, Limits::default()).unwrap();
            assert!(p.termination.is_none());
            state = p.state;
            at = t;
            let s = sensor::forward(
                model,
                Kinematics::from_supported(state, p.sample.mechanics).unwrap(),
            )
            .unwrap();
            Sample {
                time_ns: t,
                accel_m_s2: s.accel_m_s2,
                gyro_rad_s: s.gyro_rad_s,
            }
        })
        .collect()
}

fn free(model: &Mechanics, torque: f64) -> Vec<Sample> {
    observe(
        model,
        Plant::Mechanics {
            model,
            loads: Loads {
                motor_torque_nm: torque,
                ..Loads::default()
            },
        },
        0.05,
    )
}

#[test]
fn sim09_scale_and_lumped_ambiguity() {
    let nominal = closed_loop::mechanics().unwrap();
    let reference = free(&nominal, 0.04);
    let q = Quantity::synthetic;
    let compare = |m: &Mechanics, torque| {
        let rows = free(m, torque);
        assert_eq!(rows.len(), reference.len());
        for (a, b) in reference.iter().zip(rows) {
            assert_eq!(a.time_ns, b.time_ns);
            for (x, y) in a
                .accel_m_s2
                .into_iter()
                .chain(a.gyro_rad_s)
                .zip(b.accel_m_s2.into_iter().chain(b.gyro_rad_s))
            {
                assert!((x - y).abs() <= 1e-8);
            }
        }
    };
    for k in [2., 3., 1.7] {
        let mut p = nominal.parameters().clone();
        p.body_mass_kg = q(p.body_mass_kg.value * k);
        p.wheel_mass_kg = q(p.wheel_mass_kg.value * k);
        p.wheel_inertia_kg_m2 = q(p.wheel_inertia_kg_m2.value * k);
        p.body_inertia_com_kg_m2 = q(p.body_inertia_com_kg_m2.value * k);
        compare(&Mechanics::new(p).unwrap(), 0.04 * k);
    }
    for (m, mw, jw, i, l) in [(2., 0.7, 0.0005, 0.03, 0.15), (1.5, 1., 0.001, 0.015, 0.2)] {
        let mut p = nominal.parameters().clone();
        p.body_mass_kg = q(m);
        p.wheel_mass_kg = q(mw);
        p.wheel_inertia_kg_m2 = q(jw);
        p.body_inertia_com_kg_m2 = q(i);
        p.com_height_m = q(l);
        compare(&Mechanics::new(p).unwrap(), 0.04);
    }
}

#[test]
fn sim09_inverse_observations_and_rejections() {
    let model = closed_loop::mechanics().unwrap();
    let f = fixture(0.05);
    let rows = observe(
        &model,
        Plant::Constrained {
            model: &model,
            mode: Mode::Anchored {
                loads: Loads::default(),
            },
        },
        0.05,
    );
    let noise = Noise {
        gyro_sigma: 0.,
        accel_sigma: 0.,
    };
    let estimate = identify::fit(f, &rows, noise).unwrap();
    assert!((estimate.beta / (4. * 9.80665) - 1.).abs() < 1e-4);
    assert!(estimate.profile_95.is_none());
    assert!(estimate.whitened_sensitivity > 0.);
    assert_eq!(
        identify::fit(
            f,
            &rows,
            Noise {
                gyro_sigma: 10.,
                accel_sigma: 100.
            }
        ),
        Err(Error::NonUnique)
    );
    let mut bad = rows.clone();
    bad[3].time_ns = bad[2].time_ns;
    assert_eq!(identify::fit(f, &bad, noise), Err(Error::InvalidInput));
    bad = rows.clone();
    bad[3].accel_m_s2[1] = 1.;
    assert_eq!(identify::fit(f, &bad, noise), Err(Error::ModelMismatch));
    assert_eq!(
        identify::fit(
            Fixture {
                anchored_gravity_only: false,
                ..f
            },
            &rows,
            noise
        ),
        Err(Error::UnsupportedFixture)
    );
    assert_eq!(
        identify::fit(fixture(0.), &rows, noise),
        Err(Error::InsufficientExcitation)
    );
}

#[test]
fn sim09_prediction_negative_control() {
    let beta = 4. * 9.80665;
    let model = closed_loop::mechanics().unwrap();
    for angle in [-0.2, -0.1, 0.1, 0.2] {
        let reference = observe(
            &model,
            Plant::Constrained {
                model: &model,
                mode: Mode::Anchored {
                    loads: Loads::default(),
                },
            },
            angle,
        );
        let score = |b| {
            identify::predict(fixture(angle), b, &times())
                .unwrap()
                .iter()
                .zip(&reference)
                .map(|(x, y)| {
                    (x.sample.gyro_rad_s[1] - y.gyro_rad_s[1]).powi(2)
                        + (x.sample.accel_m_s2[0] - y.accel_m_s2[0]).powi(2)
                        + (x.sample.accel_m_s2[2] - y.accel_m_s2[2]).powi(2)
                })
                .sum::<f64>()
        };
        let wrong = score(beta * 1.2);
        assert!(wrong > 1e-4);
        assert!(score(beta) < wrong * 0.25);
        assert!(score(beta) < 1e-10);
    }
}

fn anchored_rows(beta: f64, angle: f64, sx: f64) -> (Fixture, Vec<Sample>) {
    let mut p = closed_loop::mechanics().unwrap().parameters().clone();
    let m = p.body_mass_kg.value;
    let l = p.com_height_m.value;
    p.body_inertia_com_kg_m2 = Quantity::synthetic(m * p.gravity_m_s2.value * l / beta - m * l * l);
    p.imu_offset_m[0] = Quantity::synthetic(sx);
    let model = Mechanics::new(p).unwrap();
    let f = Fixture {
        offset_x_m: sx,
        ..fixture(angle)
    };
    (
        f,
        observe(
            &model,
            Plant::Constrained {
                model: &model,
                mode: Mode::Anchored {
                    loads: Loads::default(),
                },
            },
            angle,
        ),
    )
}

fn independent_cost(f: Fixture, beta: f64, rows: &[Sample], noise: Noise) -> f64 {
    let times: Vec<_> = rows.iter().map(|r| r.time_ns).collect();
    let predicted = identify::predict(f, beta, &times).unwrap();
    let mut cost = 0.0;
    for (p, r) in predicted.iter().zip(rows) {
        for axis in 0..3 {
            cost += ((p.sample.accel_m_s2[axis] - r.accel_m_s2[axis]) / noise.accel_sigma).powi(2);
            cost += ((p.sample.gyro_rad_s[axis] - r.gyro_rad_s[axis]) / noise.gyro_sigma).powi(2);
        }
    }
    cost
}

#[test]
fn sim09_non_nominal_ratio_and_offset() {
    // All truth parameters remain in the forward fixture only.
    for (beta, angle, sx) in [(20.0, -0.05, 0.03), (50.0, 0.15, -0.04), (60.0, -0.1, 0.02)] {
        let (f, rows) = anchored_rows(beta, angle, sx);
        let estimate = identify::fit(
            f,
            &rows,
            Noise {
                gyro_sigma: 0.0,
                accel_sigma: 0.0,
            },
        )
        .unwrap();
        assert!((estimate.beta / beta - 1.0).abs() < 1e-6);
        for (p, r) in identify::predict(f, beta, &times())
            .unwrap()
            .iter()
            .zip(rows)
        {
            for axis in 0..3 {
                assert!((p.sample.accel_m_s2[axis] - r.accel_m_s2[axis]).abs() < 1e-8);
                assert!((p.sample.gyro_rad_s[axis] - r.gyro_rad_s[axis]).abs() < 1e-8);
            }
        }
    }
}

#[test]
fn sim09_noisy_fit_likelihood_and_profile() {
    let (f, mut rows) = anchored_rows(50.0, 0.15, 0.0);
    let noise = Noise {
        gyro_sigma: 0.002,
        accel_sigma: 0.02,
    };
    // Deterministic nonzero six-axis residuals, not a statistical qualification.
    for (i, row) in rows.iter_mut().enumerate() {
        for axis in 0..3 {
            let phase = (3 * i + axis) as f64;
            row.accel_m_s2[axis] += noise.accel_sigma * (phase * 1.7).sin();
            row.gyro_rad_s[axis] += noise.gyro_sigma * (phase * 2.3).cos();
        }
    }
    let estimate = identify::fit(f, &rows, noise).unwrap();
    assert!((estimate.beta / 50.0 - 1.0).abs() < 0.01);
    let cost = independent_cost(f, estimate.beta, &rows, noise);
    assert!((cost - estimate.normalized_sse).abs() < 1e-8);
    assert!(cost > 1.0);
    // Perturbation with the wrong weighting must not be a better fit.
    for d in [-0.001, 0.001] {
        assert!(independent_cost(f, estimate.beta + d, &rows, noise) >= cost - 1e-8);
    }
    let [lo, hi] = estimate.profile_95.unwrap();
    assert!(lo < estimate.beta && estimate.beta < hi);
    for edge in [lo, hi] {
        assert!((independent_cost(f, edge, &rows, noise) - cost - 3.841_459).abs() < 1e-6);
    }
    let h = estimate.beta * 0.0001;
    let a = identify::predict(f, estimate.beta - h, &times()).unwrap();
    let b = identify::predict(f, estimate.beta + h, &times()).unwrap();
    let mut ss = 0.0;
    for (x, y) in a.iter().zip(b) {
        for axis in 0..3 {
            ss += ((x.sample.accel_m_s2[axis] - y.sample.accel_m_s2[axis]) / noise.accel_sigma)
                .powi(2);
            ss += ((x.sample.gyro_rad_s[axis] - y.sample.gyro_rad_s[axis]) / noise.gyro_sigma)
                .powi(2);
        }
    }
    assert!((estimate.whitened_sensitivity - ss.sqrt() / (2.0 * h)).abs() < 1e-6);
}

#[test]
fn sim09_bound_residual_and_uncertainty() {
    let f = fixture(0.05);
    let rows: Vec<_> = identify::predict(f, 5.0, &times())
        .unwrap()
        .into_iter()
        .map(|p| p.sample)
        .collect();
    let clean = Noise {
        gyro_sigma: 0.0,
        accel_sigma: 0.0,
    };
    assert_eq!(identify::fit(f, &rows, clean), Err(Error::BoundReached));
    let rows: Vec<_> = identify::predict(f, 99.999, &times())
        .unwrap()
        .into_iter()
        .map(|p| p.sample)
        .collect();
    let noisy = Noise {
        gyro_sigma: 0.002,
        accel_sigma: 0.02,
    };
    assert_eq!(identify::fit(f, &rows, noisy), Err(Error::BoundReached));
    let (f, mut rows) = anchored_rows(39.2266, 0.05, 0.0);
    // The noise-only profile is interior but wider than the existing 2% gate.
    assert_eq!(
        identify::fit(
            f,
            &rows,
            Noise {
                gyro_sigma: 0.01,
                accel_sigma: 0.1
            }
        ),
        Err(Error::ExcessiveUncertainty)
    );
    for r in &mut rows {
        r.accel_m_s2[1] = noisy.accel_sigma * 24.6_f64.sqrt();
    }
    assert_eq!(identify::fit(f, &rows, noisy), Err(Error::ModelMismatch));
}

#[test]
fn sim10_identification_admission_boundaries() {
    let (f, rows) = anchored_rows(4.0 * 9.80665, 0.05, 0.0);
    let clean = Noise {
        gyro_sigma: 0.0,
        accel_sigma: 0.0,
    };
    assert!(identify::fit(f, &rows, clean).is_ok());
    let mut bad = rows.clone();
    bad[0].time_ns = 1;
    assert_eq!(identify::fit(f, &bad, clean), Err(Error::InvalidInput));
    bad = rows.clone();
    bad.last_mut().unwrap().time_ns -= 1;
    assert_eq!(identify::fit(f, &bad, clean), Err(Error::InvalidInput));
    for nonfinite in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        bad = rows.clone();
        bad[3].accel_m_s2[0] = nonfinite;
        assert_eq!(identify::fit(f, &bad, clean), Err(Error::InvalidInput));
        bad = rows.clone();
        bad[3].gyro_rad_s[1] = nonfinite;
        assert_eq!(identify::fit(f, &bad, clean), Err(Error::InvalidInput));
    }
    for (accel_sigma, gyro_sigma) in [(0.0, 0.002), (0.02, 0.0)] {
        assert_eq!(
            identify::fit(
                f,
                &rows,
                Noise {
                    gyro_sigma,
                    accel_sigma
                }
            ),
            Err(Error::InvalidInput)
        );
    }
    for angle in [-0.3, 0.3] {
        assert_eq!(
            identify::fit(fixture(angle), &rows, clean),
            Err(Error::InvalidInput)
        );
    }
    for angle in [-0.0049, 0.0049] {
        let (f, rows) = anchored_rows(4.0 * 9.80665, angle, 0.0);
        assert_eq!(
            identify::fit(f, &rows, clean),
            Err(Error::InsufficientExcitation)
        );
    }
    for angle in [-0.005, 0.005] {
        let (f, rows) = anchored_rows(4.0 * 9.80665, angle, 0.0);
        let estimate = identify::fit(f, &rows, clean).unwrap();
        assert!((estimate.beta - 39.2266).abs() < 1e-4);
    }
}
