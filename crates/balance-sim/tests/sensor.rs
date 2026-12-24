use balance_sim::mechanics::{Mechanics, Mounting, MountingProvenance, Parameters, Quantity};
use balance_sim::sensor::{
    forward, AnalogConfig, Config, Domain, Error, Ideal, Interpolation, Kinematics, Quantizer,
    ScaleSource, Sensor,
};

const G: f64 = 9.80665;
const Q: fn(f64) -> Quantity = Quantity::synthetic;

fn fixture(axes: [i8; 3], offset: [f64; 3], gravity: f64) -> Mechanics {
    Mechanics::new(Parameters {
        body_mass_kg: Q(2.0),
        wheel_mass_kg: Q(0.5),
        wheel_inertia_kg_m2: Q(0.001),
        body_inertia_com_kg_m2: Q(0.03),
        com_forward_m: Q(0.0),
        com_height_m: Q(0.15),
        wheel_radius_m: Q(0.05),
        track_width_m: Q(0.25),
        gravity_m_s2: Q(gravity),
        translation_damping_n_s_m: Q(0.0),
        pitch_damping_nm_s_rad: Q(0.0),
        relative_damping_nm_s_rad: Q(0.0),
        rolling_resistance_n: Q(0.0),
        rolling_smoothing_m_s: Q(0.01),
        static_friction: Q(1.0),
        imu_offset_m: offset.map(Q),
        imu_mounting: Mounting {
            sensor_axes_in_body: axes,
            provenance: MountingProvenance::Synthetic,
        },
        body_vertices_m: vec![[Q(0.0), Q(0.0), Q(0.0)]],
        pitch_guard_rad: Some(Q(0.9)),
    })
    .unwrap()
}

fn close(a: f64, b: f64, tolerance: f64) {
    assert!(
        (a - b).abs() <= tolerance,
        "{a} vs {b}, tolerance={tolerance}"
    );
}

fn vec_close(a: [f64; 3], b: [f64; 3], tolerance: f64) {
    for (x, y) in a.into_iter().zip(b) {
        close(x, y, tolerance);
    }
}

fn config() -> Config {
    Config {
        accel: AnalogConfig::ideal(Quantizer::ACCEL_4G),
        gyro: AnalogConfig::ideal(Quantizer::GYRO_500_DPS),
        seed: 0x5349_4d30_3500_0001,
    }
}

#[test]
fn s1_static_translation_angular_and_centripetal() {
    let model = fixture([1, 2, 3], [0.0, 0.0, 0.1], G);
    for angle in [-2.7_f64, -0.5, 0.0, 0.5, 2.7] {
        let v = forward(
            &model,
            Kinematics {
                pitch_rad: angle,
                ..Kinematics::default()
            },
        )
        .unwrap();
        vec_close(v.accel_m_s2, [-G * angle.sin(), 0.0, G * angle.cos()], 1e-9);
        assert_eq!(v.gyro_rad_s, [0.0; 3]);
    }
    for sign in [-1.0, 1.0] {
        let cases = [
            (
                Kinematics {
                    axle_acceleration_m_s2: 3.0 * sign,
                    ..Kinematics::default()
                },
                [3.0 * sign, 0.0, G],
                [0.0; 3],
            ),
            (
                Kinematics {
                    pitch_acceleration_rad_s2: 8.0 * sign,
                    ..Kinematics::default()
                },
                [0.8 * sign, 0.0, G],
                [0.0; 3],
            ),
            (
                Kinematics {
                    pitch_rate_rad_s: 4.0 * sign,
                    ..Kinematics::default()
                },
                [0.0, 0.0, G - 1.6],
                [0.0, 4.0 * sign, 0.0],
            ),
        ];
        for (k, accel, gyro) in cases {
            let ideal = forward(&model, k).unwrap();
            vec_close(ideal.accel_m_s2, accel, 1e-9);
            vec_close(ideal.gyro_rad_s, gyro, 1e-9);
        }
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn basis(axis: i8) -> [f64; 3] {
    let mut b = [0.0; 3];
    b[usize::from(axis.unsigned_abs()) - 1] = f64::from(axis.signum());
    b
}

fn world(theta: f64, b: [f64; 3]) -> [f64; 3] {
    // Independent rotation via Rodrigues' formula.
    let axis = [0.0, 1.0, 0.0];
    let perpendicular = cross(axis, b);
    std::array::from_fn(|i| {
        b[i] * theta.cos()
            + perpendicular[i] * theta.sin()
            + axis[i] * dot(axis, b) * (1.0 - theta.cos())
    })
}

#[test]
fn s1_world_vector_oracle_all_24_mountings() {
    let mut count = 0;
    for x in [-3_i8, -2, -1, 1, 2, 3] {
        for y in [-3_i8, -2, -1, 1, 2, 3] {
            for z in [-3_i8, -2, -1, 1, 2, 3] {
                let axes = [x, y, z];
                let [a, b, c] = axes.map(basis);
                if cross(a, b) != c {
                    continue;
                }
                count += 1;
                let offset = [0.073, -0.06, 0.21];
                let gravity = 9.75;
                let model = fixture(axes, offset, gravity);
                for i in -50..=50 {
                    let t = f64::from(i);
                    let truth = Kinematics {
                        pitch_rad: t * 0.061,
                        pitch_rate_rad_s: 0.13 * t - 0.4,
                        pitch_acceleration_rad_s2: 0.3 * t + 2.0,
                        axle_acceleration_m_s2: 0.1 * t + 0.6,
                    };
                    let r = world(truth.pitch_rad, offset);
                    let w = [0.0, truth.pitch_rate_rad_s, 0.0];
                    let alpha = [0.0, truth.pitch_acceleration_rad_s2, 0.0];
                    let tangential = cross(alpha, r);
                    let centripetal = cross(w, cross(w, r));
                    let axle_minus_gravity = [truth.axle_acceleration_m_s2, 0.0, gravity];
                    let f = std::array::from_fn(|j| {
                        axle_minus_gravity[j] + tangential[j] + centripetal[j]
                    });
                    let sensor_world = axes.map(|axis| world(truth.pitch_rad, basis(axis)));
                    let observed = forward(&model, truth).unwrap();
                    vec_close(observed.accel_m_s2, sensor_world.map(|u| dot(u, f)), 1e-9);
                    vec_close(observed.gyro_rad_s, sensor_world.map(|u| dot(u, w)), 1e-9);
                }
            }
        }
    }
    assert_eq!(count, 24);
}

#[test]
fn s1_supported_plant_evaluation_and_invalid_truth() {
    use balance_sim::mechanics::{Loads, State};
    let model = fixture([1, 2, 3], [0.03, 0.0, 0.1], G);
    let s = State::default();
    let evaluation = model.evaluate(s, Loads::default()).unwrap();
    let k = Kinematics::from_supported(s, evaluation).unwrap();
    vec_close(forward(&model, k).unwrap().accel_m_s2, [0.0, 0.0, G], 1e-12);
    let mut bad = evaluation;
    bad.contact.status.lost_normal_contact = true;
    assert_eq!(
        Kinematics::from_supported(s, bad),
        Err(Error::UnsupportedContact)
    );
    for n in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            forward(
                &model,
                Kinematics {
                    pitch_rad: n,
                    ..Kinematics::default()
                }
            ),
            Err(Error::NonfiniteInput)
        );
    }
    assert_eq!(
        forward(
            &model,
            Kinematics {
                pitch_rate_rad_s: f64::MAX,
                ..Kinematics::default()
            }
        ),
        Err(Error::NonfiniteCalculation)
    );
}

#[test]
fn s2_raw_quantization_exhaustive_and_half_lsb() {
    for (quantizer, domain, numerator, denominator) in [
        (Quantizer::ACCEL_4G, Domain::Accel, 122_i64, 1_i64),
        (Quantizer::GYRO_500_DPS, Domain::Gyro, 35, 2),
    ] {
        let lsb = numerator as f64 / denominator as f64;
        for code in -32768_i32..=32767 {
            let units = f64::from(code) * lsb;
            let result = quantizer.quantize(units, domain).unwrap();
            let magnitude = i64::from(code.abs()) * numerator;
            let reference =
                ((magnitude + denominator / 2) / denominator) * i64::from(code.signum());
            assert_eq!(result.raw_code, code);
            assert_eq!(result.physical, Some(reference as i32));
            assert!(result.valid());
            for offset in [-0.499, 0.499] {
                let analog = units + offset * lsb;
                let r = quantizer.quantize(analog, domain).unwrap();
                assert_eq!(r.raw_code, code);
                assert!((analog - f64::from(r.raw_code) * lsb).abs() <= lsb * 0.5);
            }
        }
        for code in [0_u32, 1, 17, 1000, 32766] {
            for sign in [-1.0, 1.0] {
                let r = quantizer
                    .quantize(sign * (f64::from(code) + 0.5) * lsb, domain)
                    .unwrap();
                assert_eq!(r.raw_code, sign as i32 * (code as i32 + 1));
            }
        }
        for code in [-32769, 32768] {
            let r = quantizer.quantize(f64::from(code) * lsb, domain).unwrap();
            assert_eq!(r.raw_code, code.clamp(-32768, 32767));
            assert!(r.saturated);
            assert!(!r.valid());
            assert!(r.physical.is_some()); // raw clip != physical API rejection
        }
    }
}

#[test]
fn s2_api_range_and_raw_saturation_are_independent() {
    let q = Quantizer {
        units_numerator: 1,
        units_denominator: 1,
        min_code: i32::MIN,
        max_code: i32::MAX,
        source: ScaleSource::Synthetic,
    };
    for (domain, bound) in [(Domain::Accel, 16_000_000), (Domain::Gyro, 2_000_000)] {
        for sign in [-1, 1] {
            let inside = q.quantize(f64::from(sign * bound), domain).unwrap();
            assert_eq!(inside.physical, Some(sign * bound));
            assert!(inside.valid());
            let outside = q.quantize(f64::from(sign * (bound + 1)), domain).unwrap();
            assert_eq!(outside.physical, None);
            assert!(!outside.saturated);
            assert!(!outside.valid());
        }
    }
    let huge = Quantizer {
        units_numerator: u32::MAX,
        ..q
    };
    let r = huge
        .quantize(i32::MAX as f64 * u32::MAX as f64 * 2.0, Domain::Gyro)
        .unwrap();
    assert!(r.saturated);
    assert_eq!(r.physical, None);
    assert_eq!(r.raw_code, i32::MAX);
    assert_eq!(
        q.quantize(f64::NAN, Domain::Accel),
        Err(Error::NonfiniteInput)
    );
    assert_eq!(
        Quantizer {
            units_denominator: 0,
            ..q
        }
        .quantize(0.0, Domain::Accel),
        Err(Error::InvalidConfiguration)
    );
}

#[test]
fn s2_physical_conversion_uses_standard_gravity_and_degrees() {
    let model = fixture([1, 2, 3], [0.0; 3], 10.0);
    let ideal = forward(
        &model,
        Kinematics {
            pitch_rate_rad_s: std::f64::consts::PI / 2.0,
            ..Kinematics::default()
        },
    )
    .unwrap();
    let sensor = Sensor::new(config(), 42, ideal).unwrap();
    let obs = sensor.acquire().unwrap();
    let code = (10.0_f64 / G * 1_000_000.0 / 122.0).round() as i32;
    assert_eq!(obs.accel_ug[2].physical, Some(code * 122));
    assert_eq!(obs.gyro_mdeg_s[1].raw_code, 5143);
    assert_eq!(obs.gyro_mdeg_s[1].physical, Some(90_003));
    assert_eq!(obs.acquisition_ns, 42);
    assert!(obs.valid());
}

#[test]
fn s2_mixing_scale_bias_drift_and_zero_noise() {
    let mut cfg = config();
    cfg.accel.mixing[0] = [Q(1.0), Q(0.2), Q(-0.1)];
    cfg.accel.mixing[1][2] = Q(0.3);
    cfg.accel.scale = [Q(2.0), Q(0.5), Q(1.0)];
    cfg.accel.bias_si = [Q(0.1), Q(-0.2), Q(0.3)];
    cfg.accel.drift_rate_si_s = [Q(0.2), Q(-0.3), Q(0.4)];
    let ideal = Ideal {
        accel_m_s2: [2.0, 3.0, 4.0],
        gyro_rad_s: [0.0; 3],
    };
    let mut sensor = Sensor::new(cfg, 100, ideal).unwrap();
    vec_close(sensor.analog_si().accel_m_s2, [4.5, 1.9, 4.3], 1e-12);
    sensor
        .advance_to(2_000_000_100, ideal, Interpolation::Linear)
        .unwrap();
    vec_close(sensor.analog_si().accel_m_s2, [4.9, 1.3, 5.1], 1e-12);
    assert_eq!(sensor.analog_si().gyro_rad_s, [0.0; 3]);
    let mut zero = Sensor::new(config(), 0, Ideal::default()).unwrap();
    for t in 1..1000 {
        zero.advance_to(t, Ideal::default(), Interpolation::Linear)
            .unwrap();
        assert_eq!(zero.analog_si(), Ideal::default());
    }
}

#[test]
fn s2_noise_distribution_replay_and_independent_streams() {
    let mut cfg = config();
    cfg.accel.noise_sigma_si = [Q(0.02); 3];
    cfg.gyro.noise_sigma_si = [Q(0.002); 3];
    let mut a = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    let mut b = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    let mut different_cfg = cfg;
    different_cfg.accel.noise_sigma_si[0] = Q(0.0);
    let mut changed = Sensor::new(different_cfg, 0, Ideal::default()).unwrap();
    let mut sum = [0.0; 6];
    let mut squares = [0.0; 6];
    let mut cross_sum = [[0.0; 6]; 6];
    let n = 100_000;
    for t in 1..=n {
        for s in [&mut a, &mut b, &mut changed] {
            s.advance_to(t, Ideal::default(), Interpolation::Hold)
                .unwrap();
        }
        assert_eq!(a, b);
        assert_eq!(a.acquire(), b.acquire());
        let v = a.analog_si();
        let other = changed.analog_si();
        assert_eq!(other.accel_m_s2[1..], v.accel_m_s2[1..]);
        assert_eq!(other.gyro_rad_s, v.gyro_rad_s);
        let x = [
            v.accel_m_s2[0] / 0.02,
            v.accel_m_s2[1] / 0.02,
            v.accel_m_s2[2] / 0.02,
            v.gyro_rad_s[0] / 0.002,
            v.gyro_rad_s[1] / 0.002,
            v.gyro_rad_s[2] / 0.002,
        ];
        for i in 0..6 {
            sum[i] += x[i];
            squares[i] += x[i] * x[i];
            for j in 0..i {
                cross_sum[i][j] += x[i] * x[j];
            }
        }
    }
    let n = n as f64;
    for i in 0..6 {
        let mean = sum[i] / n;
        let variance = squares[i] / n - mean * mean;
        assert!(mean.abs() <= 5.0 / n.sqrt(), "axis {i}, mean={mean}");
        assert!(
            (variance - 1.0).abs() <= 0.03,
            "axis {i}, variance={variance}"
        );
        println!("S2 normalized axis {i}: mean={mean:.8}, variance={variance:.8}");
        for j in 0..i {
            assert!((cross_sum[i][j] / n - mean * sum[j] / n).abs() <= 0.03);
        }
    }
}

#[test]
fn s2_drift_stream_is_independent_of_white_noise() {
    let mut cfg = config();
    cfg.accel.drift_sigma_si_sqrt_s = [Q(0.05); 3];
    let mut a = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    cfg.gyro.noise_sigma_si = [Q(0.01); 3];
    let mut b = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    for t in 1..=1000 {
        a.advance_to(t * 1_000_000, Ideal::default(), Interpolation::Hold)
            .unwrap();
        b.advance_to(t * 1_000_000, Ideal::default(), Interpolation::Hold)
            .unwrap();
        assert_eq!(a.analog_si().accel_m_s2, b.analog_si().accel_m_s2);
    }
    let drift = a.analog_si().accel_m_s2;
    assert!(drift.iter().all(|x| *x != 0.0));
    assert_ne!(drift[0], drift[1]);
}

#[test]
fn s2_causal_filter_step_ramp_and_physical_knots() {
    let mut cfg = config();
    cfg.accel.filter_tau_s = Some(Q(0.002));
    cfg.gyro.filter_tau_s = Some(Q(0.004));
    let input = |value| Ideal {
        accel_m_s2: [value; 3],
        gyro_rad_s: [value; 3],
    };
    let mut sensor = Sensor::new(cfg, 0, input(0.0)).unwrap();
    sensor.replace_at_current_time(input(1.0)).unwrap();
    assert_eq!(sensor.analog_si(), input(0.0)); // no noncausal jump
    for t in 1..=20 {
        sensor
            .advance_to(t * 100_000, input(1.0), Interpolation::Hold)
            .unwrap();
        let dt = t as f64 * 1e-4;
        let out = sensor.analog_si();
        close(out.accel_m_s2[0], 1.0 - (-dt / 0.002).exp(), 1e-12);
        close(out.gyro_rad_s[0], 1.0 - (-dt / 0.004).exp(), 1e-12);
    }
    let mut one = Sensor::new(cfg, 0, input(0.0)).unwrap();
    let mut many = one;
    one.advance_to(2_000_000, input(2.0), Interpolation::Linear)
        .unwrap();
    for t in 1..=20 {
        many.advance_to(t * 100_000, input(t as f64 * 0.1), Interpolation::Linear)
            .unwrap();
    }
    let actual = one.analog_si();
    for (value, tau) in [
        (actual.accel_m_s2[0], 0.002_f64),
        (actual.gyro_rad_s[0], 0.004),
    ] {
        close(
            value,
            1000.0 * (0.002 - tau * (1.0 - (-0.002 / tau).exp())),
            1e-12,
        );
    }
    vec_close(actual.accel_m_s2, many.analog_si().accel_m_s2, 1e-12);
    vec_close(actual.gyro_rad_s, many.analog_si().gyro_rad_s, 1e-12);
    let before = many;
    assert_eq!(many.acquire(), many.acquire());
    assert_eq!(many, before);
    assert_eq!(many.acquire().unwrap().acquisition_ns, 2_000_000);
    let initialized = Sensor::new(cfg, 0, input(2.0)).unwrap();
    assert_eq!(initialized.analog_si(), input(2.0)); // steady init
}

#[test]
fn s2_transactional_validation_and_time() {
    let mut invalid_scale = config();
    invalid_scale.gyro.scale[0] = Q(-1.0);
    assert_eq!(
        Sensor::new(invalid_scale, 0, Ideal::default()),
        Err(Error::InvalidConfiguration)
    );
    let mut cfg = config();
    cfg.accel.noise_sigma_si[0] = Q(0.01);
    let mut sensor = Sensor::new(cfg, 10, Ideal::default()).unwrap();
    let original = sensor;
    assert_eq!(
        sensor.advance_to(10, Ideal::default(), Interpolation::Hold),
        Err(Error::TimeNotIncreasing)
    );
    assert_eq!(
        sensor.advance_to(9, Ideal::default(), Interpolation::Hold),
        Err(Error::TimeNotIncreasing)
    );
    let invalid = Ideal {
        accel_m_s2: [f64::NAN; 3],
        gyro_rad_s: [0.0; 3],
    };
    assert_eq!(
        sensor.advance_to(11, invalid, Interpolation::Hold),
        Err(Error::NonfiniteInput)
    );
    assert_eq!(
        sensor.replace_at_current_time(invalid),
        Err(Error::NonfiniteInput)
    );
    assert_eq!(sensor, original);
    cfg.gyro.scale[0] = Q(2.0);
    let mut sensor = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    let before = sensor;
    let extreme = Ideal {
        accel_m_s2: [0.1; 3],
        gyro_rad_s: [f64::MAX; 3],
    };
    assert_eq!(
        sensor.advance_to(100, extreme, Interpolation::Linear),
        Err(Error::NonfiniteCalculation)
    );
    assert_eq!(sensor, before);
    cfg.accel.noise_sigma_si[0] = Q(-1.0);
    assert_eq!(
        Sensor::new(cfg, 0, Ideal::default()),
        Err(Error::InvalidConfiguration)
    );
    cfg.accel.noise_sigma_si[0] = Q(0.0);
    cfg.accel.filter_tau_s = Some(Q(0.0));
    assert_eq!(
        Sensor::new(cfg, 0, Ideal::default()),
        Err(Error::InvalidConfiguration)
    );
}

#[test]
fn sim06_m12_hold_discontinuity_and_small_filter_steps() {
    let mut cfg = config();
    cfg.accel.filter_tau_s = Some(Q(0.001));
    let input = |x| Ideal {
        accel_m_s2: [x; 3],
        gyro_rad_s: [x; 3],
    };
    let mut a = Sensor::new(cfg, 0, input(0.0)).unwrap();
    a.advance_to(100_000, input(1.0), Interpolation::Hold)
        .unwrap();
    assert_eq!(a.analog_si().accel_m_s2, [0.0; 3]);
    a.replace_at_current_time(input(2.0)).unwrap();
    assert_eq!(a.analog_si().gyro_rad_s, [2.0; 3]);
    let mut a = Sensor::new(cfg, 0, input(0.0)).unwrap();
    a.advance_to(1, input(1.0), Interpolation::Linear).unwrap();
    close(a.analog_si().accel_m_s2[0], 0.000000499999833333375, 1e-18);
    let mut a = Sensor::new(cfg, 0, input(0.0)).unwrap();
    a.advance_to(9_000, input(1.0), Interpolation::Linear)
        .unwrap();
    close(
        a.analog_si().accel_m_s2[0],
        1.0 - (-(-0.009_f64).exp_m1()) / 0.009,
        1e-12,
    );
    cfg.accel.quantizer.min_code = 0;
    assert!(Sensor::new(cfg, 0, input(0.0)).is_err());
    let nominal = Config::nominal(1);
    close(
        nominal.gyro.filter_tau_s.unwrap().value,
        1.0 / (std::f64::consts::TAU * 135.9),
        1e-16,
    );
}

#[test]
fn sim06_m12_brownian_sqrt_time_and_same_axis_independence() {
    let mut cfg = config();
    cfg.accel.drift_sigma_si_sqrt_s = [Q(1.0); 3];
    let mut a = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    let mut b = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    a.advance_to(1_000_000, Ideal::default(), Interpolation::Hold)
        .unwrap();
    b.advance_to(4_000_000, Ideal::default(), Interpolation::Hold)
        .unwrap();
    close(
        b.analog_si().accel_m_s2[0],
        2.0 * a.analog_si().accel_m_s2[0],
        1e-14,
    );
    cfg.accel.drift_sigma_si_sqrt_s = [Q(0.0); 3];
    cfg.accel.noise_sigma_si = [Q(1.0); 3];
    let noise = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    assert!(
        (noise.analog_si().accel_m_s2[0] - a.analog_si().accel_m_s2[0] / 0.001_f64.sqrt()).abs()
            > 1e-8
    );
    cfg.seed = cfg.seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let shifted = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    cfg.seed = cfg.seed.wrapping_sub(0x9e37_79b9_7f4a_7c15);
    let original = Sensor::new(cfg, 0, Ideal::default()).unwrap();
    assert_ne!(
        shifted.analog_si().accel_m_s2[..2],
        original.analog_si().accel_m_s2[1..]
    );
}

#[test]
fn sim06_o5_independent_noise_calendar_and_physical_knots() {
    use balance_sim::sensor_clock::ClockedSensor;
    let mut cfg = Config::nominal(19);
    cfg.accel.noise_sigma_si = [Q(1.0); 3];
    cfg.accel.drift_sigma_si_sqrt_s = [Q(0.05); 3];
    let mut coarse = ClockedSensor::new(cfg, 0, 416, Ideal::default()).unwrap();
    let mut fine = coarse;
    for _ in 0..1000 {
        let tick = coarse.next_noise_ns().unwrap();
        assert_eq!(fine.next_noise_ns().unwrap(), tick);
        while fine.time_ns() + 100_000 < tick {
            fine.advance_to(
                fine.time_ns() + 100_000,
                Ideal::default(),
                Interpolation::Linear,
            )
            .unwrap();
            let _ = fine.acquire().unwrap();
        }
        coarse
            .advance_to(tick, Ideal::default(), Interpolation::Linear)
            .unwrap();
        fine.advance_to(tick, Ideal::default(), Interpolation::Linear)
            .unwrap();
        vec_close(
            coarse.analog_si().accel_m_s2,
            fine.analog_si().accel_m_s2,
            1e-12,
        );
        assert_eq!(coarse.acquire(), fine.acquire());
    }
    let before = fine;
    assert!(fine
        .advance_to(
            fine.next_noise_ns().unwrap() + 1,
            Ideal::default(),
            Interpolation::Hold
        )
        .is_err());
    assert_eq!(fine, before);
}

#[test]
fn sim06_different_physical_mount_offsets_same_observation_prefix() {
    use balance_sim::control_adapter::inertial_sample;
    use balance_sim::sensor_clock::ClockedSensor;
    let a = fixture([1, 2, 3], [0.0, 0.0, 0.05], G);
    let b = fixture([1, 2, 3], [0.02, -0.01, 0.25], G);
    let truth = Kinematics {
        pitch_rad: 0.03,
        ..Default::default()
    };
    let ia = forward(&a, truth).unwrap();
    let ib = forward(&b, truth).unwrap();
    assert_eq!(ia, ib);
    let mut sa = ClockedSensor::new(Config::nominal(13), 0, 416, ia).unwrap();
    let mut sb = ClockedSensor::new(Config::nominal(13), 0, 416, ib).unwrap();
    for _ in 0..200 {
        let t = sa.next_noise_ns().unwrap();
        sa.advance_to(t, ia, Interpolation::Linear).unwrap();
        sb.advance_to(t, ib, Interpolation::Linear).unwrap();
        assert_eq!(
            inertial_sample(sa.acquire().unwrap()),
            inertial_sample(sb.acquire().unwrap())
        );
    }
}

#[test]
fn r1_m16_clocked_brownian_sqrt_and_upper_code_bound() {
    use balance_sim::sensor_clock::ClockedSensor;
    let mut cfg = config();
    cfg.accel.drift_sigma_si_sqrt_s = [Q(1.0); 3];
    let zero = Ideal::default();
    let mut fast = ClockedSensor::new(cfg, 0, 1000, zero).unwrap();
    let mut slow = ClockedSensor::new(cfg, 0, 250, zero).unwrap();
    fast.advance_to(1_000_000, zero, Interpolation::Hold)
        .unwrap();
    slow.advance_to(4_000_000, zero, Interpolation::Hold)
        .unwrap();
    close(
        slow.analog_si().accel_m_s2[0],
        2.0 * fast.analog_si().accel_m_s2[0],
        1e-14,
    );
    cfg.accel.quantizer.max_code = 0;
    assert_eq!(Sensor::new(cfg, 0, zero), Err(Error::InvalidConfiguration));
}

#[test]
fn sim10_r1_clocked_sensor_renews_noise_only_on_ticks() {
    use balance_sim::sensor_clock::ClockedSensor;
    let mut cfg = Config::nominal(19);
    cfg.accel.filter_tau_s = None;
    cfg.gyro.filter_tau_s = None;
    cfg.accel.noise_sigma_si = [Q(0.05); 3];
    cfg.gyro.noise_sigma_si = [Q(0.002); 3];
    let ideal = Ideal::default();
    let mut clocked = ClockedSensor::new(cfg, 0, 416, ideal).unwrap();
    let mut coarse = clocked;
    let mut sums = [0.0; 6];
    let mut squares = [0.0; 6];
    let n = 4096;
    for _ in 0..n {
        let tick = clocked.next_noise_ns().unwrap();
        let before = clocked.analog_si();
        clocked
            .advance_to(tick - 1, ideal, Interpolation::Hold)
            .unwrap();
        assert_eq!(clocked.analog_si(), before);
        clocked
            .advance_to(tick, ideal, Interpolation::Hold)
            .unwrap();
        coarse.advance_to(tick, ideal, Interpolation::Hold).unwrap();
        let value = clocked.analog_si();
        assert_eq!(value, coarse.analog_si());
        for (i, x) in value
            .accel_m_s2
            .into_iter()
            .chain(value.gyro_rad_s)
            .enumerate()
        {
            sums[i] += x;
            squares[i] += x * x;
        }
    }
    for i in 0..6 {
        let sigma = if i < 3 { 0.05 } else { 0.002 };
        let mean = sums[i] / f64::from(n);
        let variance = squares[i] / f64::from(n) - mean * mean;
        assert!(mean.abs() < 5.0 * sigma / f64::from(n).sqrt());
        assert!((variance / (sigma * sigma) - 1.0).abs() < 0.10);
    }
}
