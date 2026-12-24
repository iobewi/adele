//! Explicit fixture reactions and feasible ideal relative-speed constraints.
//! No constraint is inferred from motor phase, and no state is projected or reset.
use crate::clock;
use crate::mechanics::{self, Evaluation, Loads, Mechanics, State};
use crate::motor::{self, Command, ExternalLoads, Motor, Sample};

const RESIDUAL_LIMIT: f64 = 1e-10;
const MISMATCH_NS: u64 = 10_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    InvalidDemand,
    IncompatibleVelocity,
    IncompatibleAcceleration,
    IncompatibleTorque { required_nm: f64, available_nm: f64 },
    DisabledIdeal,
    OutsideEnvelope,
    NumericalResidual,
    Mechanics(mechanics::Error),
    Motor(motor::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "constraint error: {self:?}")
    }
}

impl std::error::Error for Error {}

impl From<mechanics::Error> for Error {
    fn from(error: mechanics::Error) -> Self {
        Self::Mechanics(error)
    }
}

impl From<motor::Error> for Error {
    fn from(error: motor::Error) -> Self {
        Self::Motor(error)
    }
}

/// Equal actuator commands/parameters on the two wheels (straight plant).
#[derive(Clone, Copy, Debug)]
pub enum Mode<'a> {
    /// An independent external axle fixture, not a brake on relative rotor motion.
    Anchored { loads: Loads },
    /// Relative rotor is mechanically immobilized by an external reaction pair.
    Jam {
        motor: &'a Motor,
        command: Command,
        loads: ExternalLoads,
    },
    /// Ideal field speed is imposed only when the required electromagnetic
    /// torque, rate and acceleration are feasible. No dynamic phase is implied.
    Ideal {
        motor: &'a Motor,
        enabled: bool,
        rate_rad_s: f64,
        acceleration_rad_s2: f64,
        slew_limit_rad_s2: f64,
        loads: ExternalLoads,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reaction {
    /// External generalized horizontal force at the axle, separate from ground H.
    AnchorForceN(f64),
    /// Sum of the two applied fixture reaction torques (wheel/body pairs).
    JamTorqueNm(f64),
    /// Electromagnetic torque per wheel, excluding passive detent and friction.
    IdealTorque {
        per_wheel_nm: f64,
        available_nm: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResultPoint {
    pub mechanics: Evaluation,
    pub energy_j: f64,
    pub power_w: f64,
    pub motors: Option<[Sample; 2]>,
    pub reaction: Reaction,
}

/// Acceleration response of the constraint coordinate to one unit of
/// generalized reaction, using the qualified scaled mass matrix.
fn compliance(sample: Evaluation, j: [f64; 2]) -> Result<f64, Error> {
    let a = sample.mass.a_kg.sqrt();
    let c = sample.mass.c_kg_m2.sqrt();
    let rho = sample.mass.b_kg_m / a / c;
    let det = 1.0 - rho * rho;
    let u = j[0] / a;
    let v = j[1] / c;
    let result = (u - rho * v).powi(2) / det + v * v;
    if !result.is_finite() || result <= 0.0 {
        return Err(Error::NumericalResidual);
    }
    Ok(result)
}

fn close(actual: f64, expected: f64) -> bool {
    actual.is_finite()
        && expected.is_finite()
        && (actual - expected).abs() <= RESIDUAL_LIMIT * actual.abs().max(expected.abs()).max(1.0)
}

fn coordinate_acceleration(sample: Evaluation, j: [f64; 2]) -> f64 {
    j[0] * sample.axle_acceleration_m_s2 + j[1] * sample.pitch_acceleration_rad_s2
}

fn reaction(sample: Evaluation, j: [f64; 2], acceleration: f64) -> Result<f64, Error> {
    let value = (acceleration - coordinate_acceleration(sample, j)) / compliance(sample, j)?;
    if !value.is_finite() {
        return Err(Error::NumericalResidual);
    }
    Ok(value)
}

impl Mode<'_> {
    /// Evaluate the prescribed rate at an RK stage, not a future request.
    pub(crate) fn at_elapsed(mut self, seconds: f64) -> Self {
        if let Self::Ideal {
            rate_rad_s,
            acceleration_rad_s2,
            ..
        } = &mut self
        {
            *rate_rad_s += *acceleration_rad_s2 * seconds;
        }
        self
    }

    /// Instantaneous reaction calculation. Contact validity is reported by
    /// Mechanics; callers must not advance unsupported contact.
    pub fn evaluate(self, model: &Mechanics, state: State) -> Result<ResultPoint, Error> {
        let r = model.parameters().wheel_radius_m.value;
        let relative = [1.0 / r, -1.0];
        let angle = state.position_m / r - state.pitch_rad;
        let rate = state.velocity_m_s / r - state.pitch_rate_rad_s;
        let (sample, energy, power, motors, diagnostic) = match self {
            Self::Anchored { mut loads } => {
                let base = model.evaluate(state, loads)?;
                if state.velocity_m_s != 0.0 {
                    return Err(Error::IncompatibleVelocity);
                }
                let force = reaction(base, [1.0, 0.0], 0.0)?;
                loads.axle_force_n += force;
                let sample = model.evaluate(state, loads)?;
                if !close(sample.axle_acceleration_m_s2, 0.0) {
                    return Err(Error::NumericalResidual);
                }
                (
                    sample,
                    sample.energy_j,
                    sample.power_w,
                    None,
                    Reaction::AnchorForceN(force),
                )
            }
            Self::Jam {
                motor,
                command,
                loads,
            } => {
                if !close(rate, 0.0) {
                    return Err(Error::IncompatibleVelocity);
                }
                // The fixture prescribes exact zero rotor speed. A tiny
                // integration residual is not a physical reversal.
                let wheel = motor.evaluate(command, angle, 0.0)?;
                let mut loads = Loads {
                    motor_torque_nm: 2.0 * wheel.transmitted_nm,
                    axle_force_n: loads.axle_force_n,
                    body_moment_nm: loads.body_moment_nm,
                };
                let base = model.evaluate(state, loads)?;
                let torque = reaction(base, relative, 0.0)?;
                loads.motor_torque_nm += torque;
                let sample = model.evaluate(state, loads)?;
                if !close(coordinate_acceleration(sample, relative), 0.0) {
                    return Err(Error::NumericalResidual);
                }
                (
                    sample,
                    sample.energy_j + 2.0 * wheel.detent_energy_j,
                    sample.power_w - 2.0 * wheel.detent_nm * rate,
                    Some([wheel; 2]),
                    Reaction::JamTorqueNm(torque),
                )
            }
            Self::Ideal {
                motor,
                enabled,
                rate_rad_s,
                acceleration_rad_s2,
                slew_limit_rad_s2,
                loads,
            } => {
                if !enabled {
                    return Err(Error::DisabledIdeal);
                }
                if !rate_rad_s.is_finite()
                    || !acceleration_rad_s2.is_finite()
                    || !slew_limit_rad_s2.is_finite()
                    || slew_limit_rad_s2 <= 0.0
                {
                    return Err(Error::InvalidDemand);
                }
                if acceleration_rad_s2.abs() > slew_limit_rad_s2 {
                    return Err(Error::IncompatibleAcceleration);
                }
                if !close(rate, rate_rad_s) {
                    return Err(Error::IncompatibleVelocity);
                }
                if rate_rad_s.abs() > 15_000.0 * motor.step_increment_rad() {
                    return Err(Error::InvalidDemand);
                }
                // Query the instantaneous envelopes and passive terms only.
                // This ephemeral probe is not a dynamic field phase or a reset.
                let wheel = motor.evaluate(
                    Command {
                        enabled: true,
                        position_rad: angle,
                        rate_rad_s,
                    },
                    angle,
                    rate,
                )?;
                if !wheel.rotor_in_domain || !wheel.command_in_domain {
                    return Err(Error::OutsideEnvelope);
                }
                let mut loads = Loads {
                    motor_torque_nm: 2.0 * (wheel.detent_nm + wheel.friction_nm),
                    axle_force_n: loads.axle_force_n,
                    body_moment_nm: loads.body_moment_nm,
                };
                let base = model.evaluate(state, loads)?;
                let torque = reaction(base, relative, acceleration_rad_s2)?;
                let per_wheel = torque / 2.0;
                if per_wheel.abs() > wheel.available_nm {
                    return Err(Error::IncompatibleTorque {
                        required_nm: per_wheel,
                        available_nm: wheel.available_nm,
                    });
                }
                loads.motor_torque_nm += torque;
                let sample = model.evaluate(state, loads)?;
                if !close(
                    coordinate_acceleration(sample, relative),
                    acceleration_rad_s2,
                ) {
                    return Err(Error::NumericalResidual);
                }
                (
                    sample,
                    sample.energy_j + 2.0 * wheel.detent_energy_j,
                    sample.power_w - 2.0 * wheel.detent_nm * rate,
                    None,
                    Reaction::IdealTorque {
                        per_wheel_nm: per_wheel,
                        available_nm: wheel.available_nm,
                    },
                )
            }
        };
        if !energy.is_finite() || !power.is_finite() {
            return Err(Error::NumericalResidual);
        }
        Ok(ResultPoint {
            mechanics: sample,
            energy_j: energy,
            power_w: power,
            motors,
            reaction: diagnostic,
        })
    }
}

/// Fixture-only mismatch monitor. Observations must delimit threshold
/// changes; the caller must schedule the returned persistence deadline.
/// Latched until an explicit new monitor is initialized.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JamMonitor {
    time_ns: u64,
    since_ns: Option<u64>,
    latched: bool,
}

impl JamMonitor {
    pub const fn new(time_ns: u64) -> Self {
        Self {
            time_ns,
            since_ns: None,
            latched: false,
        }
    }

    pub const fn mismatch(&self) -> bool {
        self.latched
    }

    pub const fn time_ns(&self) -> u64 {
        self.time_ns
    }

    pub fn deadline_ns(&self) -> Result<Option<u64>, clock::Error> {
        if self.latched {
            return Ok(None);
        }
        self.since_ns
            .map(|t| t.checked_add(MISMATCH_NS).ok_or(clock::Error::Overflow))
            .transpose()
    }

    pub fn observe(
        &mut self,
        time_ns: u64,
        command_rate: f64,
        rotor_rate: f64,
    ) -> Result<(), clock::Error> {
        if time_ns < self.time_ns {
            return Err(clock::Error::TimeRegression);
        }
        if !command_rate.is_finite() || !rotor_rate.is_finite() {
            return Err(clock::Error::InvalidRate);
        }
        self.latched |= self
            .deadline_ns()?
            .is_some_and(|deadline| time_ns >= deadline);
        self.since_ns = if command_rate.abs() >= 1.0 && rotor_rate.abs() < 0.01 {
            self.since_ns.or(Some(time_ns))
        } else {
            None
        };
        self.time_ns = time_ns;
        Ok(())
    }
}
