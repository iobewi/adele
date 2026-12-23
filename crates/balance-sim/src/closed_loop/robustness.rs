//! Frozen SIM-08 synthetic sensitivity cases. No selection or retuning.
use super::{mechanics, motor, schedule, Fixture, Gains, SLEW_RAD_S2};
use crate::acquisition::Schedule;
use crate::mechanics::{Mechanics, Quantity};
use crate::motor::{Knot, Motor, Passive, TorqueCurve};
use crate::sensor;
use balance_control::Gain;

pub const PULSE_START_NS: u64 = 4_000_000_000;
pub const PULSE_END_NS: u64 = 4_100_000_000;
pub const RECOVERY_END_NS: u64 = 6_100_000_000;
pub const MATCH_NS: u64 = 100_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parameter {
    Mass,
    Inertia,
    Height,
    WheelMass,
    WheelInertia,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Case {
    Nominal,
    Matched,
    Scale(Parameter, i32),
    TorqueLow,
    OffsetUm(i32),
    BiasMg(i32),
    FilterOff,
    Slew50,
    Compute200,
    Latency1ms,
    Drop(u32),
    DampingMilli(i32),
    Detent,
    Friction,
    Passive,
    Pulse(i32),
    LateDelivery,
    ContactGuard,
}

impl Case {
    pub fn name(self) -> String {
        match self {
            Self::Nominal => "nominal".into(),
            Self::Matched => "matched".into(),
            Self::Scale(p, percent) => format!("{p:?}{percent:+}"),
            Self::TorqueLow => "torque-20".into(),
            Self::OffsetUm(v) => format!("offset-um{v:+}"),
            Self::BiasMg(v) => format!("bias-mg{v:+}"),
            Self::FilterOff => "filter-off".into(),
            Self::Slew50 => "slew50".into(),
            Self::Compute200 => "compute200".into(),
            Self::Latency1ms => "latency1ms".into(),
            Self::Drop(n) => format!("drop{n}"),
            Self::DampingMilli(v) => format!("damping-milli{v}"),
            Self::Detent => "detent".into(),
            Self::Friction => "friction".into(),
            Self::Passive => "passive".into(),
            Self::Pulse(v) => format!("pulse{v:+}"),
            Self::LateDelivery => "late-delivery".into(),
            Self::ContactGuard => "contact-guard".into(),
        }
    }

    pub const fn required_r1(self) -> bool {
        matches!(
            self,
            Self::Scale(
                Parameter::Mass | Parameter::Inertia | Parameter::Height,
                -10 | 10
            )
        )
    }

    pub const fn matched(self) -> bool {
        matches!(self, Self::Matched | Self::Pulse(_))
    }

    pub const fn force(self, elapsed_ns: u64) -> f64 {
        match self {
            Self::Pulse(n) if elapsed_ns >= PULSE_START_NS && elapsed_ns < PULSE_END_NS => n as f64,
            _ => 0.0,
        }
    }

    pub const fn drops(self) -> u32 {
        match self {
            Self::Drop(n) => n,
            _ => 0,
        }
    }

    pub const fn late_gate_ns(self) -> u64 {
        if matches!(self, Self::Pulse(_)) {
            RECOVERY_END_NS
        } else {
            2_000_000_000
        }
    }
}

pub fn cases(fixture: Fixture) -> Vec<Case> {
    let mut result = vec![Case::Nominal, Case::Matched];
    for p in [
        Parameter::Mass,
        Parameter::Inertia,
        Parameter::Height,
        Parameter::WheelMass,
        Parameter::WheelInertia,
    ] {
        for percent in [-20, -10, 10, 20] {
            if percent == -20
                || percent == 20
                || matches!(p, Parameter::Mass | Parameter::Inertia | Parameter::Height)
            {
                result.push(Case::Scale(p, percent));
            }
        }
    }
    result.extend([
        Case::TorqueLow,
        Case::FilterOff,
        Case::Slew50,
        Case::Compute200,
        Case::Latency1ms,
        Case::Drop(1),
        Case::Drop(8),
        Case::LateDelivery,
        Case::ContactGuard,
    ]);
    result.extend([-2000, -500, 500, 2000].map(Case::OffsetUm));
    result.extend([-10, -2, -1, 1, 2, 10].map(Case::BiasMg));
    result.extend([-5, -1, 1, 5].map(Case::Pulse));
    if fixture == Fixture::DynamicF6 {
        result.extend([0, 5, 20, 50, 200].map(Case::DampingMilli));
        result.extend([Case::Detent, Case::Friction, Case::Passive]);
    }
    result
}

pub fn frozen_gains(fixture: Fixture) -> Gains {
    Gains {
        kp: Gain::new(
            if fixture == Fixture::IdealF1 {
                1_000_000
            } else {
                500_000
            },
            1_000_000,
        ),
        ki: Gain::new(8_000_000, 1_000_000),
        kd: Gain::new(10_000, 1_000_000),
    }
}

pub(super) struct Setup {
    pub model: Mechanics,
    pub motor: Motor,
    pub sensor: sensor::Config,
    pub schedule: Schedule,
    pub slew: f64,
}

pub(super) fn setup(
    fixture: Fixture,
    seed: u64,
    case: Case,
) -> Result<Setup, Box<dyn std::error::Error>> {
    if !cases(fixture).contains(&case) {
        return Err("unregistered robustness case".into());
    }
    let nominal_model = mechanics()?;
    let nominal_motor = motor(fixture)?;
    let mut p = nominal_model.parameters().clone();
    let mut m = nominal_motor.parameters().clone();
    let mut imu = sensor::Config::nominal(seed);
    let mut calendar = schedule(seed);
    let mut slew = SLEW_RAD_S2;
    let q = Quantity::synthetic;
    match case {
        Case::Scale(parameter, percent) => {
            let quantity = match parameter {
                Parameter::Mass => &mut p.body_mass_kg,
                Parameter::Inertia => &mut p.body_inertia_com_kg_m2,
                Parameter::Height => &mut p.com_height_m,
                Parameter::WheelMass => &mut p.wheel_mass_kg,
                Parameter::WheelInertia => &mut p.wheel_inertia_kg_m2,
            };
            quantity.value *= 1.0 + f64::from(percent) / 100.0;
        }
        Case::TorqueLow => {
            let curve = TorqueCurve::new(
                [(0.0, 0.3), (10.0, 0.15), (30.0, 0.0)]
                    .into_iter()
                    .map(|(speed, torque)| Knot {
                        speed_rad_s: q(speed),
                        torque_nm: q(torque * 0.8),
                    })
                    .collect(),
            )?;
            m.rotor_curve = curve.clone();
            m.command_curve = curve;
        }
        Case::OffsetUm(v) => p.com_forward_m = q(f64::from(v) * 1e-6),
        Case::BiasMg(v) => imu.accel.bias_si[0] = q(f64::from(v) * 9.80665e-3),
        Case::FilterOff => {
            imu.accel.filter_tau_s = None;
            imu.gyro.filter_tau_s = None;
        }
        Case::Slew50 => slew = 50.0,
        Case::Compute200 => calendar.latency.completion_ns = 200_000,
        Case::Latency1ms => {
            calendar.latency.delivery_ns = 350_000;
            calendar.latency.transport_ns = 541_000;
        }
        Case::DampingMilli(v) => m.field_damping_nm_s_rad = q(f64::from(v) / 2000.0),
        // Explicit exploratory synthetic values; not measured motor losses.
        Case::Detent | Case::Friction | Case::Passive => {
            m.passive = Some(Passive {
                detent_nm: q(if case == Case::Friction { 0.0 } else { 0.005 }),
                friction_nm: q(if case == Case::Detent { 0.0 } else { 0.005 }),
                phase_rad: q(0.0),
                smoothing_rad_s: q(0.01),
            })
        }
        Case::ContactGuard => p.pitch_guard_rad = Some(q(2.1_f64.to_radians())),
        _ => {}
    }
    Ok(Setup {
        model: Mechanics::new(p)?,
        motor: Motor::new(m)?,
        sensor: imu,
        schedule: calendar,
        slew,
    })
}
