//! Fixed maximum step RK4 and contact/event bracketing for SIM-04.
//!
//! All externally scheduled discontinuities must delimit separate calls.
//! The caller supplies immutable loads/commands for each such interval.
use crate::clock;
use crate::constraint::{self, JamMonitor, Mode, Reaction};
use crate::mechanics::{self, Contact, ContactStatus, Evaluation, Loads, Mechanics, State};
use crate::motor::{self, Command, ExternalLoads, Motor, YawConstraint};

const SECOND_NS: f64 = 1_000_000_000.0;
// Ground rolling resistance and motor dynamics can change the contact
// margins inside a coarse step, even without a passive motor model.
const STEPPER_MAX_STEP_NS: u32 = 100_000;

/// Integration limits. One nanosecond is the event bracket resolution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Requested upper bound. All free stepper dynamics use at most 100 us
    /// internally, and event/error controls can subdivide further.
    pub max_step_ns: u32,
    pub max_trials: u32,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_step_ns: 100_000,
            max_trials: 10_000_000,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    InvalidLimits,
    TimeRegression,
    TrialBudget,
    NonfiniteCalculation,
    UnresolvedEvent,
    Mechanics(mechanics::Error),
    Motor(motor::Error),
    Constraint(constraint::Error),
    Clock(clock::Error),
    /// A feasible initial segment encountered an infeasible ideal stage.
    /// No state is committed by this error; the bracket is diagnostic.
    ConstraintEvent {
        last_supported_ns: u64,
        first_infeasible_ns: u64,
        error: constraint::Error,
    },
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "integration error: {self:?}")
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

impl From<constraint::Error> for Error {
    fn from(error: constraint::Error) -> Self {
        Self::Constraint(error)
    }
}

/// A constant-input segment of the planar plant. Commands are the authorized
/// instantaneous field phase and envelope rate, not future requests.
#[derive(Clone, Copy)]
pub enum Plant<'a> {
    Mechanics {
        model: &'a Mechanics,
        loads: Loads,
    },
    Steppers {
        model: &'a Mechanics,
        motors: [&'a Motor; 2],
        commands: [Command; 2],
        loads: ExternalLoads,
        yaw: YawConstraint,
    },
    Constrained {
        model: &'a Mechanics,
        mode: Mode<'a>,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub mechanics: Evaluation,
    pub energy_j: f64,
    pub power_w: f64,
    pub motors: Option<[motor::Sample; 2]>,
    pub reaction: Option<Reaction>,
    region: Option<[motor::EventRegion; 2]>,
    pitch_margin_rad: f64,
}

fn pitch_margin(model: &Mechanics, state: State) -> f64 {
    model
        .parameters()
        .pitch_guard_rad
        .map_or(f64::MAX, |guard| guard.value - state.pitch_rad.abs())
}

impl Plant<'_> {
    /// Algebraic evaluation at one state, including unsupported contact.
    pub fn evaluate(self, state: State) -> Result<Point, Error> {
        match self {
            Self::Mechanics { model, loads } => {
                let sample = model.evaluate(state, loads)?;
                Ok(Point {
                    energy_j: sample.energy_j,
                    power_w: sample.power_w,
                    mechanics: sample,
                    motors: None,
                    reaction: None,
                    region: None,
                    pitch_margin_rad: pitch_margin(model, state),
                })
            }
            Self::Steppers {
                model,
                motors,
                commands,
                loads,
                yaw,
            } => {
                let sample = motor::evaluate_pair(model, motors, state, commands, loads, yaw)?;
                let rate = sample.mechanics.rotor_rate_rad_s;
                Ok(Point {
                    mechanics: sample.mechanics,
                    energy_j: sample.energy_j,
                    power_w: sample.power_w,
                    motors: Some(sample.wheels),
                    reaction: None,
                    region: Some([
                        motors[0].event_region(commands[0], rate, sample.wheels[0]),
                        motors[1].event_region(commands[1], rate, sample.wheels[1]),
                    ]),
                    pitch_margin_rad: pitch_margin(model, state),
                })
            }
            Self::Constrained { model, mode } => {
                let sample = mode.evaluate(model, state)?;
                let region = if let (Mode::Jam { motor, command, .. }, Some(wheels)) =
                    (mode, sample.motors)
                {
                    Some(wheels.map(|wheel| motor.event_region(command, 0.0, wheel)))
                } else {
                    None
                };
                Ok(Point {
                    mechanics: sample.mechanics,
                    energy_j: sample.energy_j,
                    power_w: sample.power_w,
                    motors: sample.motors,
                    reaction: Some(sample.reaction),
                    region,
                    pitch_margin_rad: pitch_margin(model, state),
                })
            }
        }
    }
}

/// Last supported sample and first unsupported bracket. The invalid side is
/// diagnostic only; it is not a valid subsequent physical trajectory state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Termination {
    pub first_unsupported_ns: u64,
    pub contact: Contact,
}

/// Region changes are bracketed to one tick, not claims about physical stall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorEvent {
    pub time_ns: u64,
    pub before: [motor::PhaseStatus; 2],
    pub after: [motor::PhaseStatus; 2],
}

#[derive(Clone, Debug)]
pub struct Advance {
    pub time_ns: u64,
    pub state: State,
    pub sample: Point,
    pub work_j: f64,
    pub accepted_steps: u32,
    pub trials: u32,
    pub termination: Option<Termination>,
    pub motor_events: Vec<MotorEvent>,
    /// Newly latched fixture-only jam/command mismatch, at its exact deadline.
    pub jam_mismatch_ns: Option<u64>,
}

type Vector = [f64; 4];

fn vector(s: State) -> Vector {
    [
        s.position_m,
        s.pitch_rad,
        s.velocity_m_s,
        s.pitch_rate_rad_s,
    ]
}

fn state(v: Vector) -> State {
    State {
        position_m: v[0],
        pitch_rad: v[1],
        velocity_m_s: v[2],
        pitch_rate_rad_s: v[3],
    }
}

fn derivative(s: State, p: Point) -> Vector {
    // The external anchor imposes exactly zero axle motion; its computed
    // acceleration has already passed the numerical constraint residual.
    if matches!(p.reaction, Some(Reaction::AnchorForceN(_))) {
        return [
            0.0,
            s.pitch_rate_rad_s,
            0.0,
            p.mechanics.pitch_acceleration_rad_s2,
        ];
    }
    [
        s.velocity_m_s,
        s.pitch_rate_rad_s,
        p.mechanics.axle_acceleration_m_s2,
        p.mechanics.pitch_acceleration_rad_s2,
    ]
}

fn shifted(s: State, dv: Vector, h: f64) -> Result<State, Error> {
    let v = vector(s);
    let next = std::array::from_fn(|i| v[i] + h * dv[i]);
    if !next.iter().all(|v| v.is_finite()) {
        return Err(Error::NonfiniteCalculation);
    }
    Ok(state(next))
}

struct Trial {
    state: State,
    end: Point,
    stages: [Point; 3],
    work: f64,
}

fn rk4<'a>(
    plant_at: &impl Fn(f64) -> Plant<'a>,
    s: State,
    p: Point,
    elapsed_ns: f64,
    dt: f64,
) -> Result<Trial, Error> {
    let h = dt / SECOND_NS;
    let k1 = derivative(s, p);
    let s2 = shifted(s, k1, h * 0.5)?;
    let midpoint = plant_at(elapsed_ns + dt * 0.5);
    let p2 = midpoint.evaluate(s2)?;
    let k2 = derivative(s2, p2);
    let s3 = shifted(s, k2, h * 0.5)?;
    let p3 = midpoint.evaluate(s3)?;
    let k3 = derivative(s3, p3);
    let s4 = shifted(s, k3, h)?;
    let endpoint = plant_at(elapsed_ns + dt);
    let p4 = endpoint.evaluate(s4)?;
    let k4 = derivative(s4, p4);
    let mean = std::array::from_fn(|i| (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) / 6.0);
    let next = shifted(s, mean, h)?;
    let work = h * (p.power_w + 2.0 * p2.power_w + 2.0 * p3.power_w + p4.power_w) / 6.0;
    if !work.is_finite() {
        return Err(Error::NonfiniteCalculation);
    }
    Ok(Trial {
        state: next,
        end: endpoint.evaluate(next)?,
        stages: [p2, p3, p4],
        work,
    })
}

fn supported(p: Point) -> bool {
    p.mechanics.contact.status.is_supported()
}

/// Refuse to treat a many-boundary phase jump inside one tick as a
/// resolved event. A sampled excursion beyond pi/8 triggers subdivision
/// even if endpoint classifications happen to agree. This is a conservative
/// sampled guard, not an enclosure proof for arbitrary stiff dynamics.
fn excessive_phase_excursion(start: Point, trial: &Trial) -> bool {
    let Some(initial) = start.motors else {
        return false;
    };
    trial
        .stages
        .iter()
        .chain(std::iter::once(&trial.end))
        .any(|p| {
            p.motors.is_some_and(|samples| {
                samples.iter().zip(initial).any(|(sample, origin)| {
                    (sample.phase.error_electrical_rad - origin.phase.error_electrical_rad).abs()
                        > std::f64::consts::PI / 8.0
                })
            })
        })
}

/// Compare stage classifications; subdivide a trial before accepting it.
/// A return inside one tick with inconsistent stages is an unresolved event.
fn changed(start: Point, p: Point) -> bool {
    start.region != p.region || !supported(p)
}

fn contact_margins(p: Point) -> [f64; 4] {
    let contact = p.mechanics.contact;
    [
        contact.normal_n,
        contact.adhesion_limit_n - contact.tangential_n.abs(),
        contact.min_body_clearance_m,
        p.pitch_margin_rad,
    ]
}

/// A separate approximation at the midpoint and endpoint prevents relying
/// exclusively on RK stage states (which are not trajectory samples).
/// A quadratic interior minimum, with a discrepancy allowance from the two
/// endpoint estimates, triggers subdivision even without a sampled violation.
/// Include minima slightly outside the fitted interval and a curvature-based
/// allowance for nonquadratic contact evolution. These are conservative
/// sampled heuristics, not certified bounds on all continuous trajectories.
fn possible_contact_return(start: Point, mid: Point, end: Point, coarse: Point) -> bool {
    let a = contact_margins(start);
    let b = contact_margins(mid);
    let c = contact_margins(end);
    let d = contact_margins(coarse);
    (0..a.len()).any(|i| {
        let curvature = a[i] * 0.5 + c[i] * 0.5 - b[i];
        let slope = c[i] * 0.5 - a[i] * 0.5;
        if curvature > 0.0 && slope.abs() < 3.0 * curvature {
            let minimum = b[i] - (slope / curvature) * slope * 0.25;
            minimum <= 2.0 * (c[i] - d[i]).abs() + 0.5 * curvature
        } else {
            false
        }
    })
}

/// Absolute SI local error allowance allocated in proportion to the segment
/// duration, with a roundoff floor. No extrapolation across discontinuities.
fn excessive_local_error(coarse: State, fine: State, fraction: f64) -> bool {
    vector(coarse).into_iter().zip(vector(fine)).any(|(a, b)| {
        let roundoff = (32.0 * f64::EPSILON * a.abs().max(b.abs()).max(1.0)).min(1e-7);
        (a - b).abs() > (1e-7 * fraction).max(roundoff)
    })
}

// Keep the full set of independently sampled half-step checks together.
fn probe_uncertain(
    start: Point,
    trial: &Trial,
    first: &Trial,
    second: &Trial,
    fraction: f64,
) -> bool {
    let probe_changed = first
        .stages
        .iter()
        .chain(std::iter::once(&first.end))
        .chain(second.stages.iter())
        .chain(std::iter::once(&second.end))
        .any(|&p| changed(start, p));
    probe_changed
        || excessive_phase_excursion(start, first)
        || excessive_phase_excursion(start, second)
        || possible_contact_return(start, first.end, second.end, trial.end)
        || excessive_local_error(trial.state, second.state, fraction)
}

/// Advance a segment until the requested timestamp or the first bracketed
/// contact violation. No controller, sensor or command scheduler is invoked.
///
/// RK4 step doubling, stage checks and an interior contact-minimum estimate
/// drive subdivision. These numerical estimates are not an interval proof
/// for arbitrary stiff configurations.
pub fn advance(
    plant: Plant<'_>,
    initial: State,
    start_ns: u64,
    end_ns: u64,
    limits: Limits,
) -> Result<Advance, Error> {
    if matches!(
        plant,
        Plant::Constrained {
            mode: Mode::Jam { .. },
            ..
        }
    ) {
        return advance_monitored_jam(
            plant,
            initial,
            start_ns,
            end_ns,
            limits,
            &mut JamMonitor::new(start_ns),
        );
    }
    let plant_at = |elapsed| match plant {
        Plant::Constrained { model, mode } => Plant::Constrained {
            model,
            mode: mode.at_elapsed(elapsed / SECOND_NS),
        },
        _ => plant,
    };
    advance_with(plant_at, initial, start_ns, end_ns, limits, None)
}

/// Advance an imposed jam fixture with a persistent monitor across contiguous
/// command segments. An error leaves the caller's monitor unchanged. Callers
/// must not reuse a monitor across an unobserved gap; reset it explicitly.
pub fn advance_monitored_jam(
    plant: Plant<'_>,
    initial: State,
    start_ns: u64,
    end_ns: u64,
    limits: Limits,
    monitor: &mut JamMonitor,
) -> Result<Advance, Error> {
    let Plant::Constrained {
        mode: Mode::Jam { command, .. },
        ..
    } = plant
    else {
        return Err(constraint::Error::InvalidDemand.into());
    };
    if monitor.time_ns() != start_ns {
        return Err(Error::TimeRegression);
    }
    let mut next = *monitor;
    let result = advance_with(
        |_| plant,
        initial,
        start_ns,
        end_ns,
        limits,
        Some((&mut next, command.rate_rad_s)),
    )?;
    *monitor = next;
    Ok(result)
}

/// Interpolate the authorized rate, but never the executed STEP position.
/// The caller splits segments at every rate knot and STEP edge.
pub(crate) fn advance_rate_ramp(
    plant: Plant<'_>,
    initial: State,
    start_ns: u64,
    end_ns: u64,
    end_rate_rad_s: f64,
    limits: Limits,
) -> Result<Advance, Error> {
    let duration = end_ns.checked_sub(start_ns).ok_or(Error::TimeRegression)? as f64;
    let plant_at = |elapsed: f64| {
        if let Plant::Steppers {
            model,
            motors,
            mut commands,
            loads,
            yaw,
        } = plant
        {
            if duration > 0.0 && elapsed > 0.0 {
                for command in &mut commands {
                    if command.rate_rad_s == end_rate_rad_s {
                        continue;
                    }
                    command.rate_rad_s = if elapsed >= duration {
                        end_rate_rad_s
                    } else {
                        command.rate_rad_s
                            + (end_rate_rad_s - command.rate_rad_s) * (elapsed / duration)
                    };
                }
            }
            Plant::Steppers {
                model,
                motors,
                commands,
                loads,
                yaw,
            }
        } else {
            plant
        }
    };
    advance_with(plant_at, initial, start_ns, end_ns, limits, None)
}

fn advance_with<'a>(
    plant_at: impl Fn(f64) -> Plant<'a>,
    initial: State,
    start_ns: u64,
    end_ns: u64,
    limits: Limits,
    mut jam: Option<(&mut JamMonitor, f64)>,
) -> Result<Advance, Error> {
    if limits.max_step_ns == 0 || limits.max_step_ns > 2_000_000 || limits.max_trials == 0 {
        return Err(Error::InvalidLimits);
    }
    if end_ns < start_ns {
        return Err(Error::TimeRegression);
    }
    let initial_plant = plant_at(0.0);
    // Retain the requested coarse step for smooth mechanical convergence
    // tests. Restrict all free stepper trajectories, including F2 rolling
    // resistance without passive motors. Every RK4 trial uses the budget.
    let max_step_ns = match initial_plant {
        Plant::Steppers { .. } => limits.max_step_ns.min(STEPPER_MAX_STEP_NS),
        _ => limits.max_step_ns,
    };
    let initial_sample = initial_plant.evaluate(initial)?;
    let mut result = Advance {
        time_ns: start_ns,
        state: initial,
        sample: initial_sample,
        work_j: 0.0,
        accepted_steps: 0,
        trials: 0,
        termination: None,
        motor_events: Vec::new(),
        jam_mismatch_ns: None,
    };
    if !supported(initial_sample) {
        result.termination = Some(Termination {
            first_unsupported_ns: start_ns,
            contact: initial_sample.mechanics.contact,
        });
        return Ok(result);
    }
    if let Some((monitor, rate)) = &mut jam {
        monitor
            .observe(start_ns, *rate, 0.0)
            .map_err(Error::Clock)?;
    }
    while result.time_ns < end_ns {
        let mut remaining = end_ns - result.time_ns;
        if let Some((monitor, _)) = &jam {
            if let Some(deadline) = monitor.deadline_ns().map_err(Error::Clock)? {
                remaining = remaining.min(deadline - result.time_ns);
            }
        }
        let mut dt = remaining.min(u64::from(max_step_ns)) as u32;
        loop {
            if result.trials >= limits.max_trials {
                return Err(Error::TrialBudget);
            }
            result.trials += 1;
            let elapsed = (result.time_ns - start_ns) as f64;
            let trial = match rk4(
                &plant_at,
                result.state,
                result.sample,
                elapsed,
                f64::from(dt),
            ) {
                Ok(trial) => trial,
                Err(Error::Constraint(
                    error @ (constraint::Error::IncompatibleTorque { .. }
                    | constraint::Error::OutsideEnvelope),
                )) => {
                    if dt > 1 {
                        dt /= 2;
                        continue;
                    }
                    return Err(Error::ConstraintEvent {
                        last_supported_ns: result.time_ns,
                        first_infeasible_ns: result.time_ns + 1,
                        error,
                    });
                }
                Err(error) => return Err(error),
            };
            let stage_changed = trial.stages.iter().any(|&p| changed(result.sample, p));
            let end_changed = changed(result.sample, trial.end);
            let excessive = excessive_phase_excursion(result.sample, &trial);
            if (stage_changed || end_changed || excessive) && dt > 1 {
                dt /= 2;
                continue;
            }
            // Probe only a candidate with no observed transition; at the
            // exact event tick the bracket handling below takes precedence.
            if !stage_changed && !end_changed && !excessive {
                if limits.max_trials - result.trials < 2 {
                    return Err(Error::TrialBudget);
                }
                let half = f64::from(dt) * 0.5;
                result.trials += 1;
                let pair =
                    rk4(&plant_at, result.state, result.sample, elapsed, half).and_then(|first| {
                        result.trials += 1;
                        rk4(&plant_at, first.state, first.end, elapsed + half, half)
                            .map(|second| (first, second))
                    });
                let (first, second) = match pair {
                    Ok(pair) => pair,
                    Err(Error::Constraint(
                        error @ (constraint::Error::IncompatibleTorque { .. }
                        | constraint::Error::OutsideEnvelope),
                    )) => {
                        if dt > 1 {
                            dt /= 2;
                            continue;
                        }
                        return Err(Error::ConstraintEvent {
                            last_supported_ns: result.time_ns,
                            first_infeasible_ns: result.time_ns + 1,
                            error,
                        });
                    }
                    Err(error) => return Err(error),
                };
                if probe_uncertain(
                    result.sample,
                    &trial,
                    &first,
                    &second,
                    f64::from(dt) / (end_ns - start_ns) as f64,
                ) {
                    if dt > 1 {
                        dt /= 2;
                        continue;
                    }
                    return Err(Error::UnresolvedEvent);
                }
            }
            let next_time = result.time_ns + u64::from(dt);
            if excessive {
                return Err(Error::UnresolvedEvent);
            }
            if !supported(trial.end) {
                result.termination = Some(Termination {
                    first_unsupported_ns: next_time,
                    contact: trial.end.mechanics.contact,
                });
                return Ok(result);
            }
            if trial.stages.iter().any(|&p| !supported(p)) {
                return Err(Error::UnresolvedEvent);
            }
            if stage_changed && !end_changed {
                return Err(Error::UnresolvedEvent);
            }
            if end_changed {
                if let (Some(a), Some(b)) = (result.sample.motors, trial.end.motors) {
                    result.motor_events.push(MotorEvent {
                        time_ns: next_time,
                        before: a.map(|m| m.phase),
                        after: b.map(|m| m.phase),
                    });
                }
            }
            result.work_j += trial.work;
            if !result.work_j.is_finite() {
                return Err(Error::NonfiniteCalculation);
            }
            result.accepted_steps += 1;
            result.time_ns = next_time;
            result.state = trial.state;
            result.sample = trial.end;
            if let Some((monitor, rate)) = &mut jam {
                let was_latched = monitor.mismatch();
                monitor
                    .observe(next_time, *rate, 0.0)
                    .map_err(Error::Clock)?;
                if !was_latched && monitor.mismatch() {
                    result.jam_mismatch_ns = Some(next_time);
                }
            }
            break;
        }
    }
    Ok(result)
}

/// Contact flags at the diagnostic side of a termination bracket.
pub fn termination_status(result: &Advance) -> Option<ContactStatus> {
    result.termination.map(|event| event.contact.status)
}

#[cfg(test)]
mod contact_probe_tests {
    use super::*;
    use crate::mechanics::{Mounting, MountingProvenance, Parameters, Quantity};

    fn model() -> Mechanics {
        let q = Quantity::synthetic;
        Mechanics::new(Parameters {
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
            imu_offset_m: [q(0.0); 3],
            imu_mounting: Mounting {
                sensor_axes_in_body: [1, 2, 3],
                provenance: MountingProvenance::Synthetic,
            },
            body_vertices_m: vec![[q(0.0), q(0.0), q(0.0)]],
            pitch_guard_rad: Some(q(0.1)),
        })
        .unwrap()
    }

    fn point(model: &Mechanics, pitch_rad: f64) -> Point {
        Plant::Mechanics {
            model,
            loads: Loads::default(),
        }
        .evaluate(State {
            pitch_rad,
            ..State::default()
        })
        .unwrap()
    }

    #[test]
    fn angular_margin_and_curvature_allowance_preserve_near_contact() {
        let model = model();
        // These are supported, actual evaluated states rather than claimed
        // samples from a trajectory. The interior guard margin is positive
        // but small relative to the curvature: request further sampling.
        for sign in [-1.0, 1.0] {
            let a = point(&model, sign * 0.098);
            let b = point(&model, sign * 0.0999);
            let c = point(&model, sign * 0.098);
            assert!([a, b, c].into_iter().all(supported));
            assert!(possible_contact_return(a, b, c, c));
        }
    }

    #[test]
    fn nearby_exterior_minimum_requires_subdivision() {
        let model = model();
        // The fitted guard minimum is just outside the sampled interval.
        // All three states are supported; the positive minimum is small
        // enough that a nonquadratic excursion cannot be excluded.
        for sign in [-1.0, 1.0] {
            let a = point(&model, sign * 0.0948);
            let b = point(&model, sign * 0.0983);
            let c = point(&model, sign * 0.0998);
            assert!([a, b, c].into_iter().all(supported));
            assert!(possible_contact_return(a, b, c, c));
        }
    }

    #[test]
    fn isolated_half_step_stage_violation_requires_subdivision() {
        let model = model();
        let good = point(&model, 0.0);
        let bad = point(&model, 0.11);
        assert!(supported(good));
        assert!(!supported(bad));
        let trial = |stages| Trial {
            state: State::default(),
            end: good,
            stages,
            work: 0.0,
        };
        let coarse = trial([good; 3]);
        let first = trial([good, bad, good]);
        let second = trial([good; 3]);
        assert!(probe_uncertain(good, &coarse, &first, &second, 1.0));
        assert!(!probe_uncertain(good, &coarse, &second, &second, 1.0));
    }
}
