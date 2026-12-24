//! Instantaneous reduced stepper model (SIM-01-R2 section 4).
//!
//! No time integration, scheduler, current dynamics or automatic resynchronization.
use crate::mechanics::{self, Evaluation, Loads, Mechanics, Quantity, State};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Errors in the pointwise actuator calculation or its mechanical coupling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    InvalidConfiguration(&'static str),
    InvalidCommand,
    NonfiniteCalculation,
    UnequalWheelTorque,
    Mechanics(mechanics::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidConfiguration(name) => write!(f, "invalid actuator configuration: {name}"),
            Self::InvalidCommand => f.write_str("invalid actuator command or pulse"),
            Self::NonfiniteCalculation => f.write_str("nonfinite actuator calculation"),
            Self::UnequalWheelTorque => f.write_str("unequal wheel torque requires yaw constraint"),
            Self::Mechanics(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Mechanics(error) => Some(error),
            _ => None,
        }
    }
}

impl From<mechanics::Error> for Error {
    fn from(error: mechanics::Error) -> Self {
        Self::Mechanics(error)
    }
}

/// Torque magnitude at a nonnegative relative mechanical speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Knot {
    pub speed_rad_s: Quantity,
    pub torque_nm: Quantity,
}

/// Validated piecewise-linear curve for a single electrical configuration.
/// Outside the supplied closed speed interval the available torque is zero.
#[derive(Clone, Debug)]
pub struct TorqueCurve {
    knots: Vec<Knot>,
}

impl TorqueCurve {
    pub fn new(knots: Vec<Knot>) -> Result<Self, Error> {
        if knots.len() < 2 {
            return Err(Error::InvalidConfiguration("torque curve"));
        }
        let mut previous = None;
        for knot in &knots {
            let speed = knot.speed_rad_s.nonnegative("curve speed")?;
            knot.torque_nm.nonnegative("curve torque")?;
            if previous.is_some_and(|last| speed <= last) {
                return Err(Error::InvalidConfiguration("curve speed order"));
            }
            previous = Some(speed);
        }
        Ok(Self { knots })
    }

    fn limit(&self, speed: f64) -> (f64, bool) {
        let speed = speed.abs();
        for pair in self.knots.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            let lo = a.speed_rad_s.value;
            let hi = b.speed_rad_s.value;
            if speed >= lo && speed <= hi {
                // A constant segment has an exact value. Evaluating it as a
                // weighted sum can create a fictitious change of limiting curve.
                if speed == lo || a.torque_nm.value == b.torque_nm.value {
                    return (a.torque_nm.value, true);
                }
                if speed == hi {
                    return (b.torque_nm.value, true);
                }
                let fraction = (speed - lo) / (hi - lo);
                let torque = (1.0 - fraction) * a.torque_nm.value + fraction * b.torque_nm.value;
                return (torque, true);
            }
        }
        (0.0, false)
    }
}

/// Explicit electrical operating point; curves are supplied for this point,
/// not scaled by an assumed universal voltage/current law.
#[derive(Clone, Debug)]
pub struct ElectricalConfiguration {
    pub mode: String,
    pub current_a: Quantity,
    pub voltage_v: Quantity,
}

/// Optional passive terms per wheel, independent of electromagnetic enable.
#[derive(Clone, Copy, Debug)]
pub struct Passive {
    pub detent_nm: Quantity,
    pub friction_nm: Quantity,
    pub phase_rad: Quantity,
    pub smoothing_rad_s: Quantity,
}

/// Unvalidated configuration for a two-phase direct-drive stepper.
#[derive(Clone, Debug)]
pub struct Parameters {
    pub full_steps: u32,
    pub microsteps: u32,
    pub electrical: ElectricalConfiguration,
    pub rotor_curve: TorqueCurve,
    pub command_curve: TorqueCurve,
    pub field_damping_nm_s_rad: Quantity,
    pub passive: Option<Passive>,
}

/// Input phase and causal executed rate, both in relative mechanical units.
/// The rate is supplied by the future scheduler, not inferred from pulse count.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Command {
    pub enabled: bool,
    pub position_rad: f64,
    pub rate_rad_s: f64,
}

/// Count of already executed, forward-normalized external STEP events.
/// No clock or fractional scheduler is implemented here.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PulsePhase {
    origin_rad: f64,
    count: i64,
    increment_rad: f64,
}

impl PulsePhase {
    pub const fn count(&self) -> i64 {
        self.count
    }

    /// Apply exactly one externally authorized event. No pulse on disabled
    /// driver or zero rate; rejection leaves phase and count unchanged.
    pub fn step(&mut self, direction: i8, enabled: bool, rate_rad_s: f64) -> Result<(), Error> {
        if !enabled
            || !rate_rad_s.is_finite()
            || !matches!(direction, -1 | 1)
            || rate_rad_s * f64::from(direction) <= 0.0
        {
            return Err(Error::InvalidCommand);
        }
        self.apply_step_count(direction)
    }

    /// Only for an edge already authorized by the causal STEP clock. Its
    /// accumulated phase may reach an integer exactly at a zero-rate knot.
    pub(crate) fn apply_executed_step(
        &mut self,
        direction: i8,
        enabled: bool,
    ) -> Result<(), Error> {
        if !matches!(direction, -1 | 1) || !enabled {
            return Err(Error::InvalidCommand);
        }
        self.apply_step_count(direction)
    }

    fn apply_step_count(&mut self, direction: i8) -> Result<(), Error> {
        let next = self
            .count
            .checked_add(i64::from(direction))
            .ok_or(Error::InvalidCommand)?;
        let position = self.origin_rad + next as f64 * self.increment_rad;
        if next.unsigned_abs() > (1_u64 << 53)
            || !position.is_finite()
            || position == self.position_rad()
        {
            return Err(Error::InvalidCommand);
        }
        self.count = next;
        Ok(())
    }

    pub fn position_rad(&self) -> f64 {
        self.origin_rad + self.count as f64 * self.increment_rad
    }

    pub fn command(&self, enabled: bool, rate_rad_s: f64) -> Command {
        Command {
            enabled,
            position_rad: self.position_rad(),
            rate_rad_s,
        }
    }
}

/// Information about instantaneous phase class, not a time-dependent loss latch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhaseStatus {
    pub error_electrical_rad: f64,
    pub warning: bool,
    /// Integer-valued electrical well index relative to the synchronized origin.
    /// The reference well is half-open [-pi, pi).
    pub well: f64,
}

/// Pointwise torque and power of one wheel/stator pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub phase: PhaseStatus,
    pub command_frequency_hz: f64,
    pub rotor_in_domain: bool,
    pub command_in_domain: bool,
    pub available_nm: f64,
    pub electromagnetic_nm: f64,
    pub detent_nm: f64,
    pub friction_nm: f64,
    pub transmitted_nm: f64,
    pub detent_energy_j: f64,
    pub friction_power_w: f64,
}

/// Immutable validated instantaneous motor model.
#[derive(Clone, Debug)]
pub struct Motor {
    parameters: Parameters,
    increment_rad: f64,
    cycles_per_turn: f64,
}

impl Motor {
    pub fn new(parameters: Parameters) -> Result<Self, Error> {
        if parameters.full_steps == 0
            || !parameters.full_steps.is_multiple_of(4)
            || parameters.microsteps == 0
        {
            return Err(Error::InvalidConfiguration("step resolution"));
        }
        if parameters.electrical.mode.trim().is_empty() {
            return Err(Error::InvalidConfiguration("electrical mode"));
        }
        parameters.electrical.current_a.nonnegative("current")?;
        parameters.electrical.voltage_v.positive("voltage")?;
        parameters
            .field_damping_nm_s_rad
            .nonnegative("field damping")?;
        if let Some(passive) = parameters.passive {
            passive.detent_nm.nonnegative("detent torque")?;
            passive.friction_nm.nonnegative("passive friction")?;
            passive.phase_rad.validate("detent phase")?;
            passive.smoothing_rad_s.positive("passive smoothing")?;
        }
        let increment_rad =
            TAU / (f64::from(parameters.full_steps) * f64::from(parameters.microsteps));
        let cycles_per_turn = f64::from(parameters.full_steps / 4);
        Ok(Self {
            parameters,
            increment_rad,
            cycles_per_turn,
        })
    }

    pub const fn parameters(&self) -> &Parameters {
        &self.parameters
    }

    pub const fn step_increment_rad(&self) -> f64 {
        self.increment_rad
    }

    /// Explicit synchronized initialization only; evaluation never changes phase.
    pub fn synchronized_phase(&self, rotor_angle_rad: f64) -> Result<PulsePhase, Error> {
        if !rotor_angle_rad.is_finite() {
            return Err(Error::InvalidCommand);
        }
        Ok(PulsePhase {
            origin_rad: rotor_angle_rad,
            count: 0,
            increment_rad: self.increment_rad,
        })
    }

    /// Rotor angle and rate are relative to the stator (not absolute wheel
    /// rotation). Outside either envelope electromagnetic torque is zero.
    pub fn evaluate(
        &self,
        command: Command,
        rotor_angle_rad: f64,
        rotor_rate_rad_s: f64,
    ) -> Result<Sample, Error> {
        if !command.position_rad.is_finite()
            || !command.rate_rad_s.is_finite()
            || (!command.enabled && command.rate_rad_s != 0.0)
            || !rotor_angle_rad.is_finite()
            || !rotor_rate_rad_s.is_finite()
        {
            return Err(Error::InvalidCommand);
        }
        let delta = self.cycles_per_turn * (command.position_rad - rotor_angle_rad);
        let frequency = self.cycles_per_turn * (command.rate_rad_s.abs() / TAU);
        // Reduce around the same rounded quotient, without a second, independent
        // modulo operation: cancellation near a cycle center must not create a slip.
        let well = (delta / TAU).round();
        let remainder = (-well).mul_add(TAU, delta);
        let well = if remainder >= PI {
            well + 1.0
        } else if remainder < -PI {
            well - 1.0
        } else {
            well
        };
        if !delta.is_finite() || !frequency.is_finite() || well.abs() >= (1_u64 << 53) as f64 {
            return Err(Error::NonfiniteCalculation);
        }
        let (rotor_limit, rotor_in_domain) = self.parameters.rotor_curve.limit(rotor_rate_rad_s);
        let (command_limit, command_in_domain) =
            self.parameters.command_curve.limit(command.rate_rad_s);
        let available = if command.enabled {
            rotor_limit.min(command_limit)
        } else {
            0.0
        };
        let electromagnetic = if available > 0.0 {
            let raw = available * delta.sin()
                - self.parameters.field_damping_nm_s_rad.value
                    * (rotor_rate_rad_s - command.rate_rad_s);
            if !raw.is_finite() {
                return Err(Error::NonfiniteCalculation);
            }
            raw.clamp(-available, available)
        } else {
            0.0
        };
        let (detent, friction, energy) = if let Some(passive) = self.parameters.passive {
            let steps = f64::from(self.parameters.full_steps);
            let phase = steps * rotor_angle_rad + passive.phase_rad.value;
            (
                -passive.detent_nm.value * phase.sin(),
                -passive.friction_nm.value
                    * (rotor_rate_rad_s / passive.smoothing_rad_s.value).tanh(),
                passive.detent_nm.value / steps * (1.0 - phase.cos()),
            )
        } else {
            (0.0, 0.0, 0.0)
        };
        let transmitted = electromagnetic + detent + friction;
        let friction_power = friction * rotor_rate_rad_s;
        if ![
            available,
            detent,
            friction,
            energy,
            transmitted,
            friction_power,
        ]
        .iter()
        .all(|value| value.is_finite())
        {
            return Err(Error::NonfiniteCalculation);
        }
        Ok(Sample {
            phase: PhaseStatus {
                error_electrical_rad: delta,
                warning: delta.abs() > FRAC_PI_2,
                well,
            },
            command_frequency_hz: frequency,
            rotor_in_domain,
            command_in_domain,
            available_nm: available,
            electromagnetic_nm: electromagnetic,
            detent_nm: detent,
            friction_nm: friction,
            transmitted_nm: transmitted,
            detent_energy_j: energy,
            friction_power_w: friction_power,
        })
    }
}

/// Unequal wheel torques are excluded by default. An explicit ideal yaw
/// constraint permits them without introducing lateral mechanics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum YawConstraint {
    #[default]
    None,
    ExternalIdeal,
}

/// External loads only: the motor torque is computed by the actuator pair.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalLoads {
    pub axle_force_n: f64,
    pub body_moment_nm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoupledSample {
    pub wheels: [Sample; 2],
    pub mechanics: Evaluation,
    /// Mechanical energy including passive detent potential, if configured.
    pub energy_j: f64,
    /// Derivative of the combined energy, excluding conservative detent work.
    pub power_w: f64,
}

/// Couple two stepper torques to the existing planar model exactly once.
/// No changes to wheel inertia, passive relative damping or reaction torque.
pub fn evaluate_pair(
    mechanics: &Mechanics,
    motors: [&Motor; 2],
    state: State,
    commands: [Command; 2],
    loads: ExternalLoads,
    yaw: YawConstraint,
) -> Result<CoupledSample, Error> {
    let radius = mechanics.parameters().wheel_radius_m.value;
    let angle = state.position_m / radius - state.pitch_rad;
    let rate = state.velocity_m_s / radius - state.pitch_rate_rad_s;
    let left = motors[0].evaluate(commands[0], angle, rate)?;
    let right = motors[1].evaluate(commands[1], angle, rate)?;
    if yaw == YawConstraint::None && left.transmitted_nm != right.transmitted_nm {
        return Err(Error::UnequalWheelTorque);
    }
    let sample = mechanics.evaluate(
        state,
        Loads {
            motor_torque_nm: left.transmitted_nm + right.transmitted_nm,
            axle_force_n: loads.axle_force_n,
            body_moment_nm: loads.body_moment_nm,
        },
    )?;
    let energy_j = sample.energy_j + left.detent_energy_j + right.detent_energy_j;
    let power_w = sample.power_w - (left.detent_nm + right.detent_nm) * rate;
    if !energy_j.is_finite() || !power_w.is_finite() {
        return Err(Error::NonfiniteCalculation);
    }
    Ok(CoupledSample {
        wheels: [left, right],
        mechanics: sample,
        energy_j,
        power_w,
    })
}

/// Diagnostic region for continuous-event bracketing (not a torque law).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct EventRegion {
    phase_warning: bool,
    well: f64,
    rotor_segment: usize,
    command_segment: usize,
    rotor_in_domain: bool,
    command_in_domain: bool,
    relative_speed_sign: i8,
    limiting_curve: i8,
    saturation: i8,
}

impl Motor {
    pub(crate) fn event_region(
        &self,
        command: Command,
        rotor_rate: f64,
        sample: Sample,
    ) -> EventRegion {
        let segment = |curve: &TorqueCurve, speed: f64| {
            curve
                .knots
                .partition_point(|knot| knot.speed_rad_s.value <= speed.abs())
        };
        let sign = |value: f64| {
            if value > 0.0 {
                1
            } else if value < 0.0 {
                -1
            } else {
                0
            }
        };
        let (rotor_limit, _) = self.parameters.rotor_curve.limit(rotor_rate);
        let (command_limit, _) = self.parameters.command_curve.limit(command.rate_rad_s);
        EventRegion {
            phase_warning: sample.phase.warning,
            well: sample.phase.well,
            rotor_segment: segment(&self.parameters.rotor_curve, rotor_rate),
            command_segment: segment(&self.parameters.command_curve, command.rate_rad_s),
            rotor_in_domain: sample.rotor_in_domain,
            command_in_domain: sample.command_in_domain,
            relative_speed_sign: sign(rotor_rate),
            limiting_curve: sign(rotor_limit - command_limit),
            saturation: if sample.available_nm > 0.0
                && sample.electromagnetic_nm.abs() == sample.available_nm
            {
                sign(sample.electromagnetic_nm)
            } else {
                0
            },
        }
    }
}
