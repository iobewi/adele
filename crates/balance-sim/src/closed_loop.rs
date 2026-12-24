//! SIM-07 nominal manifest. All values are synthetic, not robot measurements.
use crate::acquisition::Schedule;
use crate::control_adapter::{Adapter, Fault, Latency};
use crate::mechanics::{self, Mechanics, Quantity};
use crate::motor::{self, Motor};
use attitude_estimator::{Calibration, EstimatorConfig, Mounting};
use balance_control::{Config, EstimatePolicy, Gain};
use pid_core::Limits;

pub const FREQUENCY_HZ: u32 = 416;
pub const MAX_STEPS_S: i32 = 15_000;
pub const SLEW_RAD_S2: f64 = 20.0;
pub const HORIZON_NS: u64 = 60_000_000_000;
pub const TRAINING_ANGLES_MDEG: [i32; 2] = [-2000, 2000];
pub const VALIDATION_ANGLES_MDEG: [i32; 4] = [-2500, -1500, 1500, 2500];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fixture {
    IdealF1,
    DynamicF6,
}

/// Exact production rational gains, not a floating-point PID implementation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains {
    pub kp: Gain,
    pub ki: Gain,
    pub kd: Gain,
}

impl Gains {
    pub const fn is_pid(self) -> bool {
        self.kp.is_valid() && self.ki.is_valid() && self.kd.is_valid() && self.ki.numerator > 0
    }

    fn configuration(self) -> Config {
        Config {
            kp: self.kp,
            kd: self.kd,
            max_steps_s: MAX_STEPS_S,
            max_abs_angle_mdeg: 30_000,
            max_sample_age_us: 7000,
            min_interval_us: 1000,
            max_interval_us: 5000,
            motor_sign: -1,
        }
    }

    pub fn adapter(self) -> Result<Adapter, Fault> {
        Adapter::new(
            0,
            self.configuration(),
            EstimatorConfig::default(),
            Calibration::IDENTITY,
            Mounting::IDENTITY,
            EstimatePolicy {
                max_abs_lateral_up_q30: (10_f64.to_radians().sin() * f64::from(1 << 30)).round()
                    as u32,
                allow_qualified_gyro_only: false,
            },
            if self.ki == Gain::new(0, 1) {
                None
            } else {
                Some((self.ki, Limits::new(-MAX_STEPS_S, MAX_STEPS_S)))
            },
        )
    }
}

pub fn diagnostic_angles_mdeg() -> impl Iterator<Item = i32> {
    (0..24).flat_map(|j| {
        let angle = 625 + 120 * j;
        [-angle, angle]
    })
}

pub const fn schedule(seed: u64) -> Schedule {
    Schedule {
        origin_ns: 0,
        hz: FREQUENCY_HZ,
        latency: Latency {
            delivery_ns: 0,
            projection_ns: 80_000,
            completion_ns: 109_000,
            transport_ns: 0,
        },
        delivery_jitter_ns: 0,
        seed,
    }
}

fn q(value: f64) -> Quantity {
    Quantity::synthetic(value)
}

pub fn mechanics() -> Result<Mechanics, mechanics::Error> {
    let mut vertices = Vec::new();
    for x in [-0.04, 0.04] {
        for y in [-0.1, 0.1] {
            for z in [0.02, 0.25] {
                vertices.push([q(x), q(y), q(z)]);
            }
        }
    }
    Mechanics::new(mechanics::Parameters {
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
        imu_mounting: mechanics::Mounting {
            sensor_axes_in_body: [1, 2, 3],
            provenance: mechanics::MountingProvenance::Synthetic,
        },
        body_vertices_m: vertices,
        pitch_guard_rad: Some(q(60_f64.to_radians())),
    })
}

pub fn motor(fixture: Fixture) -> Result<Motor, motor::Error> {
    let curve = motor::TorqueCurve::new(
        [(0.0, 0.3), (10.0, 0.15), (30.0, 0.0)]
            .into_iter()
            .map(|(speed, torque)| motor::Knot {
                speed_rad_s: q(speed),
                torque_nm: q(torque),
            })
            .collect(),
    )?;
    Motor::new(motor::Parameters {
        full_steps: 200,
        microsteps: 16,
        electrical: motor::ElectricalConfiguration {
            mode: "synthetic envelope".into(),
            current_a: q(1.0),
            voltage_v: q(5.0),
        },
        rotor_curve: curve.clone(),
        command_curve: curve,
        field_damping_nm_s_rad: q(match fixture {
            Fixture::IdealF1 => 0.0,
            Fixture::DynamicF6 => 0.05,
        }),
        passive: None,
    })
}

pub mod trial;

pub mod robustness;
