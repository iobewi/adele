//! Nominal causal closed loop. True kinematics are used only by the virtual IMU
//! and diagnostic recorder; motor demand comes only from the production adapter.
use super::robustness::{self, Case, MATCH_NS, PULSE_END_NS, PULSE_START_NS};
#[cfg(test)]
use super::{mechanics, motor, schedule, SLEW_RAD_S2};
use super::{Fixture, Gains, FREQUENCY_HZ, MAX_STEPS_S};
use crate::constraint::{self, Mode, Reaction};
use crate::control_adapter::{Adapter, CommittedSteps, Event, Fault, Observer};
use crate::drive::{inhibition_complete, Drive};
use crate::integrator::{self, Limits, Plant, Point};
use crate::mechanics::{Mechanics, State};
use crate::motor::{ExternalLoads, Motor};
use crate::observation_pipeline::Pipeline;
use crate::sensor::{self, Ideal, Interpolation, Kinematics, Observation};
use crate::sensor_clock::ClockedSensor;
use crate::slew::SlewClock;
use attitude_estimator::{EstimatorState, Immobility, ImmobilizationAssertion};
use balance_control::{ArmAuthorization, EstimatedCycle, VelocityCommand};

const KNOT_NS: u64 = 100_000;
const READY_LIMIT_NS: u64 = 5_000_000_000;
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    Horizon,
    Contact,
    Control(Fault),
    Slip,
    InfeasibleTorque,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Trace {
    pub time_ns: u64,
    pub truth: State,
    pub observation: Option<Observation>,
    pub events: Vec<Event>,
    pub applied_steps_s: Option<i32>,
    pub executed_steps_s: f64,
    pub pid: Option<pid_core::Snapshot>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Trial {
    pub fixture: Fixture,
    pub angle_mdeg: i32,
    pub gains: Gains,
    pub seed: u64,
    pub arm_ns: u64,
    pub release_ns: u64,
    pub duration_ns: u64,
    pub stop: Stop,
    pub peak_pitch_deg: f64,
    pub peak_after_two_s_deg: f64,
    pub rms_after_two_s_deg: Option<f64>,
    pub peak_displacement_m: f64,
    pub peak_velocity_m_s: f64,
    pub final_state: State,
    pub effort_steps2_s: f64,
    pub settling_ns: Option<u64>,
    pub applied_samples: u64,
    pub saturated_samples: u64,
    /// Occupancy of the command speed bound, distinct from PID clipping.
    pub speed_bound_ns: u64,
    /// Time spent approaching a requested speed rather than holding it.
    pub slew_bound_ns: u64,
    /// Trapezoidal knot-sampled torque envelope occupancy, rounded to ns.
    /// Diagnostic approximation, not a continuous-time upper bound.
    pub torque_bound_ns: u64,
    pub trace: Vec<Trace>,
    /// Axle-force impulse inferred from the physical momentum balance.
    /// Only evaluated in the nominal matched/pulse fixtures over [4,4.1] s.
    pub impulse_n_s: f64,
    pub dropped_samples: u32,
    /// Common physical-time grid for matched R2 trajectories only.
    pub comparison: Vec<(u64, f64)>,
}

fn held(model: &Mechanics, state: State) -> Result<Ideal> {
    Ok(sensor::forward(
        model,
        Kinematics {
            pitch_rad: state.pitch_rad,
            pitch_rate_rad_s: 0.0,
            pitch_acceleration_rad_s2: 0.0,
            axle_acceleration_m_s2: 0.0,
        },
    )?)
}

fn truth(model: &Mechanics, state: State, point: Point) -> Result<Ideal> {
    Ok(sensor::forward(
        model,
        Kinematics::from_supported(state, point.mechanics)?,
    )?)
}

// Nominal F1/F6 have no external drag or body moment. Combine the two
// Lagrange momentum equations so all wheel/body reaction torques cancel:
// H = p_x + p_theta/r, dH/dt = F + m*p*(g-v*omega)/r.
// Evaluate only from physical state and model parameters, never requested force.
fn pulse_balance(model: &Mechanics, state: State) -> (f64, f64) {
    let p = model.parameters();
    let m = p.body_mass_kg.value;
    let r = p.wheel_radius_m.value;
    let l = p.com_height_m.value;
    let a = p.com_forward_m.value;
    let (sin, cos) = state.pitch_rad.sin_cos();
    let b = m * (l * cos - a * sin);
    let mass = m + p.wheel_mass_kg.value + p.wheel_inertia_kg_m2.value / (r * r);
    let inertia = p.body_inertia_com_kg_m2.value + m * (l * l + a * a);
    let v = state.velocity_m_s;
    let omega = state.pitch_rate_rad_s;
    let h = mass * v + b * omega + (b * v + inertia * omega) / r;
    let gravity = m * (a * cos + l * sin) * (p.gravity_m_s2.value - v * omega) / r;
    (h, gravity)
}

fn torque_bound(point: Point) -> bool {
    if let Some(Reaction::IdealTorque {
        per_wheel_nm,
        available_nm,
    }) = point.reaction
    {
        return per_wheel_nm.abs() >= available_nm;
    }
    point.motors.is_some_and(|samples| {
        samples.iter().any(|sample| {
            !sample.rotor_in_domain
                || !sample.command_in_domain
                || sample.electromagnetic_nm.abs() >= sample.available_nm
        })
    })
}

// Twice the trapezoidal occupancy, in half-nanosecond units. Round
// once after the complete trajectory, not once per integration interval.
fn torque_occupancy_twice_ns(start_bound: bool, end_bound: bool, interval_ns: u64) -> u64 {
    (u64::from(start_bound) + u64::from(end_bound)) * interval_ns
}

fn infeasible_torque(error: &integrator::Error) -> bool {
    matches!(
        error,
        integrator::Error::Constraint(
            constraint::Error::IncompatibleTorque { .. } | constraint::Error::OutsideEnvelope
        )
    )
}

fn common_rate(command: VelocityCommand) -> Result<i32> {
    if command.left_steps_s != command.right_steps_s {
        return Err("non-planar motor command".into());
    }
    Ok(command.left_steps_s)
}

fn initialize_configured(
    model: &Mechanics,
    state: State,
    gains: Gains,
    calendar: crate::acquisition::Schedule,
    config: sensor::Config,
    observer: Option<Observer>,
) -> Result<(Adapter, Pipeline, u64, u64)> {
    let fixed = held(model, state)?;
    let mut sensor = ClockedSensor::new(config, 0, FREQUENCY_HZ, fixed)?;
    let mut adapter = gains.adapter()?;
    if let Some(observer) = observer {
        adapter.observe(observer)?;
    }
    if !adapter
        .begin_initialization(ImmobilizationAssertion::caller_asserts_physical_immobilization())?
    {
        return Err("initializer refused".into());
    }
    let mut index = 0;
    loop {
        let at = calendar.at(index)?.0;
        if at > READY_LIMIT_NS {
            return Err("initialization not valid within five seconds".into());
        }
        if at > sensor.time_ns() {
            sensor.advance_to(at, fixed, Interpolation::Linear)?;
        }
        adapter.advance_to(at)?;
        adapter.initialize_sample(sensor.acquire()?, Immobility::Maintained)?;
        index += 1;
        if adapter
            .snapshot()
            .is_some_and(|s| s.state == EstimatorState::Valid)
        {
            break;
        }
    }
    let mut pipeline = Pipeline::new(sensor, calendar, index)?;
    let arm_ns = loop {
        let at = pipeline.next_event_ns(&adapter)?;
        if at > READY_LIMIT_NS {
            return Err("reference not ready within five seconds".into());
        }
        let (_, events) = pipeline.advance_to(&mut adapter, at, fixed, fixed, false)?;
        if let Some(fault) = adapter.fault() {
            return Err(fault.into());
        }
        if events
            .iter()
            .any(|e| matches!(e, Event::Completed(Ok(EstimatedCycle::Observed(_)))))
            && adapter
                .snapshot()
                .is_some_and(|s| s.state == EstimatorState::Valid && s.reference_ready)
        {
            adapter.arm(ArmAuthorization::caller_asserts_runtime_and_physical_qualification())?;
            break at;
        }
    };
    loop {
        let at = pipeline.next_event_ns(&adapter)?;
        if at > READY_LIMIT_NS {
            return Err("first zero not applied within five seconds".into());
        }
        let (_, events) = pipeline.advance_to(&mut adapter, at, fixed, fixed, false)?;
        if let Some(fault) = adapter.fault() {
            return Err(fault.into());
        }
        if let Some(command) = events.iter().find_map(|e| match e {
            Event::Applied(command) => Some(*command),
            _ => None,
        }) {
            require_first_zero(command)?;
            return Ok((adapter, pipeline, arm_ns, at));
        }
    }
}

fn require_first_zero(command: VelocityCommand) -> Result<()> {
    if command != VelocityCommand::ZERO {
        return Err("first armed command is not zero".into());
    }
    Ok(())
}

#[cfg(test)]
fn initialize(
    model: &Mechanics,
    state: State,
    gains: Gains,
    seed: u64,
) -> Result<(Adapter, Pipeline, u64, u64)> {
    initialize_configured(
        model,
        state,
        gains,
        schedule(seed),
        sensor::Config::nominal(seed),
        None,
    )
}

#[derive(Clone, Copy)]
struct Inputs<'a> {
    model: &'a Mechanics,
    motor: &'a Motor,
    slew: f64,
    loads: ExternalLoads,
    right_loads: ExternalLoads,
}

// The ideal fixture uses the same causal rate clock but imposes a feasible
// continuous relative rotor speed, not stepper field phase. No state projection.
enum Actuator {
    Ideal(SlewClock),
    Dynamic(Drive),
}

struct Segment {
    state: State,
    time_ns: u64,
    left: Point,
    right: Point,
    stop: Option<Stop>,
}

fn ideal_plant<'a>(clock: &SlewClock, inputs: Inputs<'a>, end: u64) -> Result<Plant<'a>> {
    let Inputs {
        model,
        motor,
        slew,
        loads,
        ..
    } = inputs;
    let rate = clock.rate_steps_s();
    let dt = (end - clock.time_ns()) as f64 * 1e-9;
    if dt <= 0.0 {
        return Err("nonpositive ideal interval".into());
    }
    let acceleration = ((clock.segment_end_rate(end)? - rate) * motor.step_increment_rad() / dt)
        .clamp(-slew, slew);
    Ok(Plant::Constrained {
        model,
        mode: Mode::Ideal {
            motor,
            enabled: true,
            rate_rad_s: rate * motor.step_increment_rad(),
            acceleration_rad_s2: acceleration,
            slew_limit_rad_s2: slew,
            loads,
        },
    })
}

impl Actuator {
    fn new(fixture: Fixture, inputs: Inputs<'_>, state: State, at: u64) -> Result<Self> {
        let Inputs {
            model, motor, slew, ..
        } = inputs;
        Ok(match fixture {
            Fixture::IdealF1 => Self::Ideal(SlewClock::new(
                at,
                MAX_STEPS_S,
                slew / motor.step_increment_rad(),
            )?),
            Fixture::DynamicF6 => {
                let mut drive =
                    Drive::synchronized_slewed(model, motor, state, at, MAX_STEPS_S, slew)?;
                drive.authorize(true, 0)?;
                Self::Dynamic(drive)
            }
        })
    }

    fn next_boundary(&self) -> Result<Option<u64>> {
        Ok(match self {
            Self::Ideal(clock) => clock.next_boundary_ns()?,
            Self::Dynamic(drive) => drive.next_boundary_ns()?,
        })
    }

    fn rate(&self) -> f64 {
        match self {
            Self::Ideal(clock) => clock.rate_steps_s(),
            Self::Dynamic(drive) => drive.rate_steps_s(),
        }
    }

    fn authorize(&mut self, rate: i32) -> Result<()> {
        match self {
            Self::Ideal(clock) => {
                clock.authorize(rate);
            }
            Self::Dynamic(drive) => {
                drive.authorize(true, rate)?;
            }
        }
        Ok(())
    }

    fn inhibit(&mut self) -> Result<()> {
        match self {
            Self::Ideal(clock) => clock.disable(),
            Self::Dynamic(drive) => {
                drive.authorize(false, 0)?;
            }
        }
        Ok(())
    }

    fn is_inhibited(&self) -> Result<bool> {
        Ok(match self {
            Self::Ideal(clock) => {
                inhibition_complete(false, clock.rate_steps_s(), || clock.next_boundary_ns())?
            }
            Self::Dynamic(drive) => drive.is_inhibited()?,
        })
    }

    fn point(&mut self, inputs: Inputs<'_>, state: State, at: u64) -> Result<Point> {
        match self {
            Self::Ideal(clock) => {
                let end = clock
                    .next_boundary_ns()?
                    .unwrap_or(u64::MAX)
                    .min(at + KNOT_NS);
                Ok(ideal_plant(clock, inputs, end)?.evaluate(state)?)
            }
            Self::Dynamic(drive) => Ok(drive
                .advance_to(
                    inputs.model,
                    inputs.motor,
                    at,
                    inputs.loads,
                    Limits::default(),
                )?
                .sample),
        }
    }

    fn advance(
        &mut self,
        inputs: Inputs<'_>,
        state: State,
        start: u64,
        end: u64,
        inhibit: bool,
    ) -> Result<Segment> {
        let right_inputs = Inputs {
            loads: inputs.right_loads,
            ..inputs
        };
        match self {
            Self::Ideal(clock) => {
                let plant = ideal_plant(clock, inputs, end)?;
                let report = match integrator::advance(plant, state, start, end, Limits::default())
                {
                    Ok(report) => report,
                    Err(integrator::Error::ConstraintEvent {
                        last_supported_ns, ..
                    }) => {
                        // Repeat only the supported prefix with the original input
                        // law. Never evaluate or project an infeasible endpoint.
                        let mut supported_ns = last_supported_ns;
                        let prefix = loop {
                            match integrator::advance(
                                plant,
                                state,
                                start,
                                supported_ns,
                                Limits::default(),
                            ) {
                                Ok(prefix) => break prefix,
                                Err(integrator::Error::ConstraintEvent {
                                    last_supported_ns,
                                    ..
                                }) if last_supported_ns < supported_ns => {
                                    supported_ns = last_supported_ns;
                                }
                                Err(error) => return Err(error.into()),
                            }
                        };
                        return Ok(Segment {
                            state: prefix.state,
                            time_ns: prefix.time_ns,
                            left: prefix.sample,
                            right: prefix.sample,
                            stop: Some(Stop::InfeasibleTorque),
                        });
                    }
                    Err(error) => return Err(error.into()),
                };
                let stop = report.termination.map(|_| Stop::Contact);
                if stop.is_some() || inhibit {
                    return Ok(Segment {
                        state: report.state,
                        time_ns: report.time_ns,
                        left: report.sample,
                        right: report.sample,
                        stop,
                    });
                }
                clock.advance_to(end)?;
                let right = match self.point(right_inputs, report.state, end) {
                    Ok(point) => point,
                    Err(error)
                        if error
                            .downcast_ref::<integrator::Error>()
                            .is_some_and(infeasible_torque) =>
                    {
                        return Ok(Segment {
                            state: report.state,
                            time_ns: end,
                            left: report.sample,
                            right: report.sample,
                            stop: Some(Stop::InfeasibleTorque),
                        });
                    }
                    Err(error) => return Err(error),
                };
                Ok(Segment {
                    state: report.state,
                    time_ns: end,
                    left: report.sample,
                    right,
                    stop: if right.mechanics.contact.status.is_supported() {
                        stop
                    } else {
                        Some(Stop::Contact)
                    },
                })
            }
            Self::Dynamic(drive) => {
                let report = if inhibit {
                    drive.advance_to_inhibit(
                        inputs.model,
                        inputs.motor,
                        end,
                        inputs.loads,
                        Limits::default(),
                    )?
                } else {
                    drive.advance_to(
                        inputs.model,
                        inputs.motor,
                        end,
                        inputs.loads,
                        Limits::default(),
                    )?
                };
                let right = if report.termination.is_none()
                    && !inhibit
                    && inputs.loads != inputs.right_loads
                {
                    let change = drive.advance_to(
                        inputs.model,
                        inputs.motor,
                        end,
                        inputs.right_loads,
                        Limits::default(),
                    )?;
                    change.sample
                } else {
                    report.sample
                };
                let stop = if report.termination.is_some()
                    || !right.mechanics.contact.status.is_supported()
                {
                    Some(Stop::Contact)
                } else if drive.synchronism().slipped() || drive.synchronism().persistent_loss() {
                    Some(Stop::Slip)
                } else {
                    None
                };
                Ok(Segment {
                    state: report.state,
                    time_ns: report.time_ns,
                    left: report.left_sample,
                    right,
                    stop,
                })
            }
        }
    }
}

fn verify_inhibited(actuator: &Actuator, adapter: &Adapter) -> Result<()> {
    if !actuator.is_inhibited()? || adapter.demand().is_some() {
        return Err("terminal inhibition incomplete".into());
    }
    Ok(())
}

/// One deterministic nominal scenario. Short horizons are useful only for
/// regression; C2 requires the full frozen horizon and separate modal evidence.
pub fn run(
    fixture: Fixture,
    gains: Gains,
    angle_mdeg: i32,
    seed: u64,
    horizon_ns: u64,
) -> Result<Trial> {
    run_configured(fixture, gains, angle_mdeg, seed, horizon_ns, Case::Nominal)
}

/// Execute a registered sensitivity case with the frozen production gains,
/// except the explicitly named PD contact negative control.
pub fn run_robust(
    fixture: Fixture,
    angle_mdeg: i32,
    seed: u64,
    horizon_ns: u64,
    case: Case,
) -> Result<Trial> {
    // Explicit engineering negative control, never a selected PID trial.
    let gains = if case == Case::ContactGuard {
        Gains {
            kp: balance_control::Gain::new(1, 1),
            ki: balance_control::Gain::new(0, 1),
            kd: balance_control::Gain::new(1, 100),
        }
    } else {
        robustness::frozen_gains(fixture)
    };
    run_configured(fixture, gains, angle_mdeg, seed, horizon_ns, case)
}

/// Run the same qualified nominal scenario with an opt-in passive observer.
pub fn run_observed(
    fixture: Fixture,
    angle_mdeg: i32,
    seed: u64,
    horizon_ns: u64,
    observer: Observer,
) -> Result<()> {
    let setup = robustness::setup(fixture, seed, Case::Nominal)?;
    run_with_setup(
        fixture,
        robustness::frozen_gains(fixture),
        angle_mdeg,
        horizon_ns,
        Case::Nominal,
        setup,
        seed,
        Some(observer),
    )
    .map(|_| ())
}

/// Live exploratory inputs, separate from the qualified scenarios.
#[derive(Clone, Copy, Debug, Default)]
pub struct BenchInput {
    /// Signed longitudinal speed request, mm/s, range -300..300.
    pub speed_mm_s: i32,
    /// Explicit brake request, including before the first drive.
    pub brake: bool,
    /// Optional new external force, mN, accepted only when can_push is true.
    pub push_mn: Option<i32>,
}

pub const BENCH_PULSE_NS: u64 = 100_000_000;
pub const BENCH_MAX_SPEED_MM_S: i32 = 300;

/// The callback receives only the causal calendar time and pulse eligibility.
/// A navigation reference is computed from committed STEP and IMU samples;
/// no physical truth enters the control law.
pub fn run_bench(
    angle_mdeg: i32,
    seed: u64,
    horizon_ns: u64,
    observer: Observer,
    mut input: impl FnMut(u64, bool) -> BenchInput,
) -> Result<()> {
    let fixture = Fixture::DynamicF6;
    run_with_input(
        fixture,
        robustness::frozen_gains(fixture),
        angle_mdeg,
        horizon_ns,
        Case::Nominal,
        robustness::setup(fixture, seed, Case::Nominal)?,
        seed,
        Some(observer),
        Some(&mut input),
    )
    .map(|_| ())
}

#[derive(Default)]
struct Navigation {
    active: bool,
    target: f64,
    reference: f64,
    measured: Option<f64>,
    last_ns: Option<u64>,
    anchor: Option<(u64, i64, i32)>,
}
impl Navigation {
    fn update(
        &mut self,
        at: u64,
        demand: i32,
        brake: bool,
        observed: Option<crate::control_adapter::CommittedObservation>,
    ) -> i32 {
        self.active |= demand != 0 || brake;
        if !self.active {
            return 0;
        }
        let dt = self
            .last_ns
            .replace(at)
            .map_or(0.0, |previous| (at - previous) as f64 * 1e-9);
        let Some(o) = observed.filter(|o| {
            o.armed
                && o.fault.is_none()
                && o.attitude.state == EstimatorState::Valid
                && o.attitude.reference_ready
        }) else {
            self.anchor = None;
            self.measured = None;
            self.target = 0.0;
            self.reference = 0.0;
            return 0;
        };
        // Require a truly paired timestamp. Do not mix a fresh counter with an older tilt.
        if let (Some(w), Some(t), Some(Ok((pitch, _)))) =
            (o.wheels, o.attitude.sample_time, o.attitude.pitch_and_rate)
        {
            if w.sample_time_us == t.us()
                && at / 1000 >= t.us()
                && at / 1000 - t.us() <= 7_000
                && w.steps_per_revolution != 0
            {
                let current = (t.us(), w.emitted_steps, pitch);
                if let Some((old_time, count, old_pitch)) = self.anchor {
                    if current.0 > old_time && current.0 - old_time >= 50_000 {
                        let seconds = (current.0 - old_time) as f64 * 1e-6;
                        let relative = (i128::from(current.1) - i128::from(count)) as f64
                            * std::f64::consts::TAU
                            / w.steps_per_revolution as f64;
                        let tilt = (f64::from(pitch) - f64::from(old_pitch)).to_radians() / 1000.0;
                        self.measured =
                            Some(w.radius_um as f64 * 1e-6 * (relative + tilt) / seconds);
                        self.anchor = Some(current);
                    }
                } else {
                    self.anchor = Some(current);
                }
            }
        }
        // An unavailable or stale paired velocity observation cannot request a lean.
        if self.anchor.is_none_or(|a| at / 1000 - a.0 > 100_000) {
            self.anchor = None;
            self.measured = None;
        }
        let Some(speed) = self.measured else {
            self.target = 0.0;
            self.reference = 0.0;
            return 0;
        };
        let request = f64::from(demand.clamp(-BENCH_MAX_SPEED_MM_S, BENCH_MAX_SPEED_MM_S)) / 1000.0;
        self.target += (request - self.target).clamp(-0.2 * dt, 0.2 * dt);
        let desired = ((self.target - speed) * 6000.0).clamp(-2000.0, 2000.0);
        // Limit reference slew and retain derivative on measurement in the PID.
        self.reference += (desired - self.reference).clamp(-4000.0 * dt, 4000.0 * dt);
        self.reference.round() as i32
    }
}

fn run_configured(
    fixture: Fixture,
    gains: Gains,
    angle_mdeg: i32,
    seed: u64,
    horizon_ns: u64,
    case: Case,
) -> Result<Trial> {
    if horizon_ns == 0 || horizon_ns > super::HORIZON_NS || angle_mdeg.unsigned_abs() > 30_000 {
        return Err("invalid nominal trial".into());
    }
    let setup = robustness::setup(fixture, seed, case)?;
    run_with_setup(
        fixture, gains, angle_mdeg, horizon_ns, case, setup, seed, None,
    )
}

/// Exploratory comparison only: hold synthetic m, l and all other known
/// parameters fixed, and conditionally map beta to body inertia. The ratio
/// alone does NOT identify inertia on an unknown physical robot.
pub fn run_synthetic_beta(
    fixture: Fixture,
    angle_mdeg: i32,
    seed: u64,
    horizon_ns: u64,
    beta: f64,
) -> Result<Trial> {
    if !beta.is_finite() || beta <= 0.0 {
        return Err("invalid conditional beta".into());
    }
    let mut setup = robustness::setup(fixture, seed, Case::Nominal)?;
    setup.model = conditional_beta_model(&setup.model, beta)?;
    run_with_setup(
        fixture,
        robustness::frozen_gains(fixture),
        angle_mdeg,
        horizon_ns,
        Case::Nominal,
        setup,
        seed,
        None,
    )
}

fn conditional_beta_model(model: &Mechanics, beta: f64) -> Result<Mechanics> {
    let mut p = model.parameters().clone();
    let m = p.body_mass_kg.value;
    let l = p.com_height_m.value;
    let a = p.com_forward_m.value;
    p.body_inertia_com_kg_m2 = crate::mechanics::Quantity::synthetic(
        m * p.gravity_m_s2.value * l / beta - m * (l * l + a * a),
    );
    Mechanics::new(p).map_err(Into::into)
}

fn advance_calendar_event(
    actuator: &mut Actuator,
    adapter: &Adapter,
    inputs: Inputs<'_>,
    state: State,
    start: u64,
    end: u64,
) -> Result<Segment> {
    let watchdog = adapter
        .watchdog_deadline_ns()?
        .is_some_and(|deadline| deadline == end);
    actuator.advance(inputs, state, start, end, watchdog)
}

#[allow(clippy::too_many_arguments)]
fn run_with_setup(
    fixture: Fixture,
    gains: Gains,
    angle_mdeg: i32,
    horizon_ns: u64,
    case: Case,
    setup: robustness::Setup,
    seed: u64,
    observer: Option<Observer>,
) -> Result<Trial> {
    run_with_input(
        fixture, gains, angle_mdeg, horizon_ns, case, setup, seed, observer, None,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_with_input(
    fixture: Fixture,
    gains: Gains,
    angle_mdeg: i32,
    horizon_ns: u64,
    case: Case,
    setup: robustness::Setup,
    seed: u64,
    observer: Option<Observer>,
    mut bench: Option<&mut dyn FnMut(u64, bool) -> BenchInput>,
) -> Result<Trial> {
    if horizon_ns == 0 || horizon_ns > super::HORIZON_NS || angle_mdeg.unsigned_abs() > 30_000 {
        return Err("invalid nominal trial".into());
    }
    let model = setup.model;
    let motor = setup.motor;
    let mut inputs = Inputs {
        model: &model,
        motor: &motor,
        slew: setup.slew,
        loads: ExternalLoads::default(),
        right_loads: ExternalLoads::default(),
    };
    let mut state = State {
        pitch_rad: (f64::from(angle_mdeg) / 1000.0).to_radians(),
        ..State::default()
    };
    let (mut adapter, mut pipeline, arm_ns, release_ns) =
        initialize_configured(&model, state, gains, setup.schedule, setup.sensor, observer)?;
    let mut actuator = Actuator::new(fixture, inputs, state, release_ns)?;
    let mut point = actuator.point(inputs, state, release_ns)?;
    pipeline.replace_truth(truth(&model, state, point)?)?;
    let mut at = release_ns;
    let end = release_ns + horizon_ns;
    let mut result = Trial {
        fixture,
        angle_mdeg,
        gains,
        seed,
        arm_ns,
        release_ns,
        duration_ns: 0,
        stop: Stop::Horizon,
        peak_pitch_deg: state.pitch_rad.to_degrees().abs(),
        peak_after_two_s_deg: 0.0,
        rms_after_two_s_deg: None,
        peak_displacement_m: 0.0,
        peak_velocity_m_s: 0.0,
        final_state: state,
        effort_steps2_s: 0.0,
        settling_ns: Some(0),
        applied_samples: 0,
        saturated_samples: 0,
        speed_bound_ns: 0,
        slew_bound_ns: 0,
        torque_bound_ns: 0,
        trace: Vec::new(),
        impulse_n_s: 0.0,
        dropped_samples: 0,
        comparison: if case.matched() {
            vec![(0, state.pitch_rad.to_degrees())]
        } else {
            Vec::new()
        },
    };
    let mut torque_twice_ns = 0_u64;
    let mut rms_integral = 0.0;
    let mut rms_duration = 0.0;
    let mut late_injected = false;
    let mut pulse = None::<(u64, i32)>;
    let mut navigation = Navigation::default();
    while at < end {
        let elapsed = at - release_ns;
        let mut next = pipeline
            .next_event_ns(&adapter)?
            .min(actuator.next_boundary()?.unwrap_or(u64::MAX))
            .min(at + KNOT_NS)
            .min(end);
        if case.matched() {
            next = next.min(release_ns + (elapsed / MATCH_NS + 1) * MATCH_NS);
        }
        inputs.loads.axle_force_n = case.force(elapsed);
        inputs.right_loads.axle_force_n = case.force(next - release_ns);
        if let Some(bench) = bench.as_deref_mut() {
            if pulse.is_some_and(|(until, _)| at >= until) {
                pulse = None;
            }
            let can_push = pulse.is_none() && end - at >= BENCH_PULSE_NS;
            let command = bench(at, can_push);
            adapter.navigation_reference(navigation.update(
                at,
                command.speed_mm_s,
                command.brake,
                adapter.committed_observation(),
            ));
            if let Some(force) = command.push_mn {
                if !can_push || force == 0 || force.unsigned_abs() > 2000 {
                    return Err("invalid bench force".into());
                }
                pulse = Some((at + BENCH_PULSE_NS, force));
            }
            if let Some((until, force)) = pulse {
                next = next.min(until);
                inputs.loads.axle_force_n = f64::from(force) / 1000.0;
                inputs.right_loads.axle_force_n = if next == until {
                    0.0
                } else {
                    inputs.loads.axle_force_n
                };
            }
        }
        if next <= at {
            return Err("nonprogressing event calendar".into());
        }
        #[cfg(test)]
        let watchdog_witness = if let Some((witness_state, witness_point)) =
            tests::inject_watchdog_witness(&mut actuator, &adapter, inputs, state, at, next)
        {
            state = witness_state;
            point = witness_point;
            true
        } else {
            false
        };
        let demand = adapter.demand().map(common_rate).transpose()?.unwrap_or(0);
        let initial_rate = actuator.rate();
        let segment = match advance_calendar_event(&mut actuator, &adapter, inputs, state, at, next)
        {
            Ok(segment) => segment,
            Err(error)
                if error
                    .downcast_ref::<integrator::Error>()
                    .is_some_and(infeasible_torque) =>
            {
                Segment {
                    state,
                    time_ns: at,
                    left: point,
                    right: point,
                    stop: Some(Stop::InfeasibleTorque),
                }
            }
            Err(error) => return Err(error),
        };
        #[cfg(test)]
        if watchdog_witness {
            tests::check_watchdog_witness(&actuator);
        }
        let interval_ns = segment.time_ns - at;
        let dt = interval_ns as f64 * 1e-9;
        // The common grid splits both pulse endpoints exactly. Infer the
        // actual impulse on the supported prefix, including a terminal knot.
        if case.matched() && (PULSE_START_NS..PULSE_END_NS).contains(&elapsed) {
            let (h0, g0) = pulse_balance(&model, state);
            let (h1, g1) = pulse_balance(&model, segment.state);
            result.impulse_n_s += h1 - h0 - (g0 + g1) * dt * 0.5;
        }
        if demand.unsigned_abs() == MAX_STEPS_S as u32 {
            result.speed_bound_ns += interval_ns;
        }
        if (initial_rate - f64::from(demand)).abs() > 1e-9 {
            result.slew_bound_ns += interval_ns;
        }
        torque_twice_ns +=
            torque_occupancy_twice_ns(torque_bound(point), torque_bound(segment.left), interval_ns);
        result.effort_steps2_s += f64::from(demand).powi(2) * dt;
        let previous = state.pitch_rad.to_degrees();
        state = segment.state;
        at = segment.time_ns;
        let elapsed = at - release_ns;
        let angle = state.pitch_rad.to_degrees();
        result.duration_ns = elapsed;
        result.final_state = state;
        result.peak_pitch_deg = result.peak_pitch_deg.max(angle.abs());
        result.peak_displacement_m = result.peak_displacement_m.max(state.position_m.abs());
        result.peak_velocity_m_s = result.peak_velocity_m_s.max(state.velocity_m_s.abs());
        if angle.abs() > 1.0 {
            result.settling_ns = None;
        } else if result.settling_ns.is_none() {
            result.settling_ns = Some(elapsed);
        }
        if case.matched()
            && (elapsed.is_multiple_of(MATCH_NS) || at == end || segment.stop.is_some())
        {
            result.comparison.push((elapsed, angle));
        }
        // Exclude the declared pulse/recovery window from steady-state metrics.
        let gate = if matches!(case, Case::Pulse(_)) && elapsed > PULSE_START_NS {
            case.late_gate_ns()
        } else {
            2_000_000_000
        };
        if elapsed > gate {
            let included = (elapsed - gate) as f64 * 1e-9;
            let interval = dt.min(included);
            let start_angle = if interval < dt {
                angle + (previous - angle) * interval / dt
            } else {
                previous
            };
            result.peak_after_two_s_deg = result
                .peak_after_two_s_deg
                .max(angle.abs())
                .max(start_angle.abs());
            rms_integral += (start_angle.powi(2) + angle.powi(2)) * interval * 0.5;
            rms_duration += interval;
        }
        if let Some(stop) = segment.stop {
            let events = adapter.inhibit_at(at)?;
            // The dynamic contact path already disables a stopped drive.
            // The ideal clock must still be explicitly inhibited.
            if stop != Stop::Contact || matches!(&actuator, Actuator::Ideal(_)) {
                actuator.inhibit()?;
            }
            verify_inhibited(&actuator, &adapter)?;
            result.stop = stop;
            result.trace.push(Trace {
                time_ns: elapsed,
                truth: state,
                observation: None,
                events,
                applied_steps_s: adapter.demand().map(common_rate).transpose()?,
                executed_steps_s: actuator.rate(),
                pid: None,
            });
            break;
        }
        point = segment.right;
        let acquisition_due = pipeline.next_acquisition_ns()? == at;
        // Passive read of the already executed STEP accumulator, after the
        // physical boundary and before the IMU acquisition at this knot.
        // F1 has continuous ideal rotor motion, not applied field pulses.
        if acquisition_due && adapter.committed_observation().is_some() {
            if let Actuator::Dynamic(drive) = &actuator {
                let geometry = model.parameters();
                let motor_config = motor.parameters();
                adapter.capture_steps(CommittedSteps {
                    sample_time_us: at / 1000,
                    emitted_steps: drive.count(),
                    radius_um: (geometry.wheel_radius_m.value * 1e6).round() as u64,
                    track_width_um: (geometry.track_width_m.value * 1e6).round() as u64,
                    steps_per_revolution: u64::from(motor_config.full_steps)
                        * u64::from(motor_config.microsteps),
                    max_steps_per_s: MAX_STEPS_S as u64,
                });
            }
        }
        let due = acquisition_due && elapsed >= PULSE_START_NS;
        let missing = due && result.dropped_samples < case.drops();
        let delivery = if due && case == Case::LateDelivery && !late_injected {
            late_injected = true;
            Some(9_000_000)
        } else {
            None
        };
        let (observation, mut events) = pipeline.advance_with_delivery(
            &mut adapter,
            at,
            truth(&model, state, segment.left)?,
            truth(&model, state, segment.right)?,
            missing,
            delivery,
        )?;
        result.dropped_samples += u32::from(missing);
        inputs.loads = inputs.right_loads;
        if let Some(fault) = adapter.fault() {
            actuator.inhibit()?;
            verify_inhibited(&actuator, &adapter)?;
            result.stop = Stop::Control(fault);
            result.trace.push(Trace {
                time_ns: elapsed,
                truth: state,
                observation,
                events,
                applied_steps_s: adapter.demand().map(common_rate).transpose()?,
                executed_steps_s: actuator.rate(),
                pid: None,
            });
            break;
        }
        let applied = adapter.demand().map(common_rate).transpose()?;
        if events.iter().any(|e| matches!(e, Event::Applied(_))) {
            let rate = applied.ok_or("applied command unavailable")?;
            actuator.authorize(rate)?;
            result.applied_samples += 1;
            if adapter
                .pid_snapshot()
                .map_or(rate.unsigned_abs() == MAX_STEPS_S as u32, |p| p.saturated)
            {
                result.saturated_samples += 1;
            }
            point = match actuator.point(inputs, state, at) {
                Ok(point) => point,
                Err(error)
                    if error
                        .downcast_ref::<integrator::Error>()
                        .is_some_and(infeasible_torque) =>
                {
                    events.extend(adapter.inhibit_at(at)?);
                    actuator.inhibit()?;
                    verify_inhibited(&actuator, &adapter)?;
                    result.stop = Stop::InfeasibleTorque;
                    result.trace.push(Trace {
                        time_ns: elapsed,
                        truth: state,
                        observation,
                        events,
                        applied_steps_s: adapter.demand().map(common_rate).transpose()?,
                        executed_steps_s: actuator.rate(),
                        pid: None,
                    });
                    break;
                }
                Err(error) => return Err(error),
            };
            pipeline.replace_truth(truth(&model, state, point)?)?;
        }
        if observation.is_some() || !events.is_empty() {
            result.trace.push(Trace {
                time_ns: elapsed,
                truth: state,
                observation,
                events,
                applied_steps_s: applied,
                executed_steps_s: actuator.rate(),
                pid: adapter.pid_snapshot().copied(),
            });
        }
    }
    result.torque_bound_ns = torque_twice_ns.div_ceil(2);
    if rms_duration > 0.0 {
        result.rms_after_two_s_deg = Some((rms_integral / rms_duration).sqrt());
    }
    adapter.publish_observation(true);
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bench_navigation_and_disturbances_use_physical_loop() {
        let fixture = Fixture::DynamicF6;
        let gains = robustness::frozen_gains(fixture);
        let run_input = |input: &mut dyn FnMut(u64, bool) -> BenchInput| {
            run_with_input(
                fixture,
                gains,
                0,
                6_000_000_000,
                Case::Nominal,
                robustness::setup(fixture, 1, Case::Nominal).unwrap(),
                1,
                Some(Box::new(|_| {})),
                Some(input),
            )
            .unwrap()
        };
        let plain = run(fixture, gains, 0, 1, 6_000_000_000).unwrap();
        assert_eq!(plain, run_input(&mut |_, _| BenchInput::default()));
        for sign in [-1, 1] {
            let mut start = None;
            let driven = run_input(&mut |at, _| {
                let elapsed = at - *start.get_or_insert(at);
                BenchInput {
                    speed_mm_s: if elapsed < 4_000_000_000 {
                        sign * 100
                    } else {
                        0
                    },
                    push_mn: None,
                    brake: false,
                }
            });
            eprintln!("drive {sign}: {:?}, {:?}", driven.stop, driven.final_state);
            assert_eq!(driven.stop, Stop::Horizon);
            assert!(driven.final_state.position_m * f64::from(sign) > 0.05);
            assert!(driven.final_state.velocity_m_s.abs() < 0.05);
        }
        let mut push = Some(1000);
        let disturbed = run_input(&mut |_, can_push| BenchInput {
            speed_mm_s: 0,
            brake: false,
            push_mn: if can_push { push.take() } else { None },
        });
        assert_ne!(disturbed.trace, plain.trace);
        // An explicit stop after an idle push activates the outer loop,
        // unlike an untouched bench (whose nominal trajectory is unchanged).
        let mut push = Some(2000);
        let coast = run_input(&mut |_, can_push| BenchInput {
            push_mn: if can_push { push.take() } else { None },
            ..BenchInput::default()
        });
        let mut push = Some(2000);
        let mut stopped = false;
        let braked = run_input(&mut |at, can_push| {
            let brake = at >= 500_000_000 && !stopped;
            stopped |= brake;
            BenchInput {
                brake,
                push_mn: if can_push { push.take() } else { None },
                ..BenchInput::default()
            }
        });
        assert_eq!(braked.stop, Stop::Horizon);
        assert!(braked.final_state.velocity_m_s.abs() < coast.final_state.velocity_m_s.abs());
        assert!(braked.final_state.velocity_m_s.abs() < 0.03);
    }

    #[test]
    fn gui02_passive_observer_keeps_headless_trial_identical() {
        for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
            let gains = robustness::frozen_gains(fixture);
            let plain = run(fixture, gains, 1500, 1, 20_000_000).unwrap();
            let observed = run_with_setup(
                fixture,
                gains,
                1500,
                20_000_000,
                Case::Nominal,
                robustness::setup(fixture, 1, Case::Nominal).unwrap(),
                1,
                Some(Box::new(|_| {})),
            )
            .unwrap();
            assert_eq!(plain, observed);
        }
    }

    #[test]
    fn gui06b_observes_actual_step_counters_without_changing_trial() {
        use std::sync::{Arc, Mutex};
        for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
            let samples = Arc::new(Mutex::new(Vec::new()));
            let copy = samples.clone();
            let observed = run_with_setup(
                fixture,
                robustness::frozen_gains(fixture),
                1500,
                1_000_000_000,
                Case::Nominal,
                robustness::setup(fixture, 1, Case::Nominal).unwrap(),
                1,
                Some(Box::new(move |observation| {
                    copy.lock().unwrap().push(observation.wheels)
                })),
            )
            .unwrap();
            let plain = run(
                fixture,
                robustness::frozen_gains(fixture),
                1500,
                1,
                1_000_000_000,
            )
            .unwrap();
            assert_eq!(observed, plain);
            let samples = samples.lock().unwrap();
            assert!(!samples.is_empty());
            if fixture == Fixture::IdealF1 {
                assert!(samples.iter().all(Option::is_none));
            } else {
                let steps: Vec<_> = samples.iter().flatten().collect();
                assert!(!steps.is_empty());
                assert!(steps
                    .windows(2)
                    .all(|p| p[0].sample_time_us <= p[1].sample_time_us));
                assert!(steps.iter().any(|s| s.emitted_steps != 0));
            }
        }
    }

    use balance_control::Gain;

    // This fixture is compiled only in unit tests. It arranges an actual
    // pending STEP on the production calendar's watchdog event, and reads
    // the drive before the terminal cleanup can hide an incorrectly emitted edge.
    thread_local! {
        static WATCHDOG_WITNESS: std::cell::Cell<Option<bool>> = const { std::cell::Cell::new(None) };
    }

    pub(super) fn inject_watchdog_witness(
        actuator: &mut Actuator,
        adapter: &Adapter,
        inputs: Inputs<'_>,
        state: State,
        at: u64,
        next: u64,
    ) -> Option<(State, Point)> {
        if WATCHDOG_WITNESS.get() != Some(false)
            || adapter.watchdog_deadline_ns().unwrap() != Some(next)
        {
            return None;
        }
        // The loop chose the real watchdog deadline; arrange a pulse with
        // exactly that timestamp without substituting the loop's advance call.
        let start = next - 1_000_000;
        assert!(start <= at && at < next);
        assert!(matches!(actuator, Actuator::Dynamic(_)));
        let mut drive =
            Drive::synchronized(inputs.model, inputs.motor, state, start, MAX_STEPS_S).unwrap();
        drive.authorize(true, 1000).unwrap();
        let prefix = drive
            .advance_to(
                inputs.model,
                inputs.motor,
                at,
                inputs.loads,
                Limits::default(),
            )
            .unwrap();
        assert!(prefix.termination.is_none());
        // The authorized field may already accelerate the rotor before
        // its first STEP. Preserve that actual test-fixture prefix.
        assert_eq!(drive.count(), 0);
        assert_eq!(drive.next_boundary_ns().unwrap(), Some(next));
        *actuator = Actuator::Dynamic(drive);
        Some((prefix.state, prefix.sample))
    }

    pub(super) fn check_watchdog_witness(actuator: &Actuator) {
        let Actuator::Dynamic(drive) = actuator else {
            panic!("expected dynamic drive");
        };
        assert_eq!(drive.count(), 0, "STEP executed at watchdog expiration");
        assert!(drive.is_inhibited().unwrap());
        WATCHDOG_WITNESS.set(Some(true));
    }

    #[test]
    fn sim10_r1_watchdog_priority_in_actual_loop() {
        WATCHDOG_WITNESS.set(Some(false));
        let trial = run_robust(Fixture::DynamicF6, 0, 1, 4_020_000_000, Case::Drop(8)).unwrap();
        assert_eq!(WATCHDOG_WITNESS.replace(None), Some(true));
        assert_eq!(trial.stop, Stop::Control(Fault::Watchdog));
        assert!(trial.dropped_samples > 0);
        let last = trial.trace.last().unwrap();
        assert!(last.events.contains(&Event::Inhibited(Fault::Watchdog)));
        assert_eq!(last.applied_steps_s, None);
        assert_eq!(last.executed_steps_s, 0.0);
    }

    #[test]
    fn sim10_r1_adapter_applies_angle_and_age_limits() {
        let model = mechanics().unwrap();
        for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
            let gains = robustness::frozen_gains(fixture);
            for sign in [-1.0, 1.0] {
                let state = |angle: f64| State {
                    pitch_rad: (sign * angle).to_radians(),
                    ..State::default()
                };
                assert!(initialize(&model, state(29.95), gains, 1).is_ok());
                let error = initialize(&model, state(30.05), gains, 1)
                    .err()
                    .expect("over-limit attitude was accepted");
                assert_eq!(
                    error.downcast_ref::<Fault>(),
                    Some(&Fault::Production(
                        balance_control::EstimatedFault::Controller(
                            balance_control::Fault::ExcessiveTilt
                        )
                    ))
                );
            }
            let (mut adapter, _, _, _) = initialize(&model, State::default(), gains, 1).unwrap();
            let sample_us = adapter.snapshot().unwrap().sample_time.unwrap().us();
            let expiry = (sample_us + 7001) * 1000;
            assert_eq!(adapter.watchdog_deadline_ns().unwrap(), Some(expiry));
            adapter.advance_to(expiry - 1).unwrap();
            assert_eq!(adapter.fault(), None);
            assert_eq!(adapter.demand(), Some(VelocityCommand::ZERO));
            let events = adapter.advance_to(expiry).unwrap();
            assert!(events.contains(&Event::Inhibited(Fault::Watchdog)));
            assert_eq!(adapter.fault(), Some(Fault::Watchdog));
            assert_eq!(adapter.demand(), None);
        }
    }

    #[test]
    fn sim10_watchdog_precedes_dynamic_step() {
        let model = mechanics().unwrap();
        let state = State::default();
        let fixture = Fixture::DynamicF6;
        let motor = motor(fixture).unwrap();
        let (adapter, _, _, _) =
            initialize(&model, state, robustness::frozen_gains(fixture), 1).unwrap();
        let deadline = adapter.watchdog_deadline_ns().unwrap().unwrap();
        let start = deadline - 1_000_000;
        let inputs = Inputs {
            model: &model,
            motor: &motor,
            slew: SLEW_RAD_S2,
            loads: ExternalLoads::default(),
            right_loads: ExternalLoads::default(),
        };
        let mut drive = Drive::synchronized(&model, &motor, state, start, MAX_STEPS_S).unwrap();
        drive.authorize(true, 1000).unwrap();
        assert_eq!(drive.next_boundary_ns().unwrap(), Some(deadline));
        let mut actuator = Actuator::Dynamic(drive);
        let segment =
            advance_calendar_event(&mut actuator, &adapter, inputs, state, start, deadline)
                .unwrap();
        assert!(segment.stop.is_none());
        let Actuator::Dynamic(drive) = actuator else {
            unreachable!()
        };
        assert_eq!(drive.count(), 0);
        assert!(drive.is_inhibited().unwrap());
        // Negative witness: without an inhibit the coincident STEP executes.
        let mut drive = Drive::synchronized(&model, &motor, state, start, MAX_STEPS_S).unwrap();
        drive.authorize(true, 1000).unwrap();
        let mut actuator = Actuator::Dynamic(drive);
        actuator
            .advance(inputs, state, start, deadline, false)
            .unwrap();
        let Actuator::Dynamic(drive) = actuator else {
            unreachable!()
        };
        assert_eq!(drive.count(), 1);
    }

    #[test]
    fn sim10_closed_loop_safeguards() {
        for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
            let config = robustness::frozen_gains(fixture).configuration();
            assert_eq!(config.max_abs_angle_mdeg, 30_000);
            assert_eq!(config.max_sample_age_us, 7000);
        }
        assert!(require_first_zero(VelocityCommand::ZERO).is_ok());
        for command in [
            VelocityCommand {
                left_steps_s: 1,
                right_steps_s: 0,
            },
            VelocityCommand {
                left_steps_s: 0,
                right_steps_s: -1,
            },
        ] {
            assert!(require_first_zero(command).is_err());
        }
    }

    #[test]
    fn sim10_conditional_beta_inertia() {
        let model = mechanics().unwrap();
        for (beta, expected) in [(39.2266, 0.03), (47.07192, 0.0175)] {
            let derived = conditional_beta_model(&model, beta).unwrap();
            let p = derived.parameters();
            assert!((p.body_inertia_com_kg_m2.value - expected).abs() < 1e-12);
            let mut reference = model.parameters().clone();
            reference.body_inertia_com_kg_m2 = p.body_inertia_com_kg_m2;
            assert_eq!(&reference, p);
        }
        let mut p = model.parameters().clone();
        p.com_forward_m = crate::mechanics::Quantity::synthetic(0.02);
        let shifted = Mechanics::new(p).unwrap();
        let derived = conditional_beta_model(&shifted, 39.2266).unwrap();
        assert!((derived.parameters().body_inertia_com_kg_m2.value - 0.0292).abs() < 1e-12);
        assert!(conditional_beta_model(&model, 100.0).is_err());
    }

    #[test]
    fn sim07_torque_occupancy_includes_both_limits() {
        assert_eq!(torque_occupancy_twice_ns(true, false, 100), 100);
        assert_eq!(torque_occupancy_twice_ns(false, true, 100), 100);
        assert_eq!(torque_occupancy_twice_ns(true, true, 100), 200);
        assert_eq!(torque_occupancy_twice_ns(false, false, 100), 0);
        let half_ticks =
            torque_occupancy_twice_ns(true, false, 1) + torque_occupancy_twice_ns(false, true, 1);
        assert_eq!(half_ticks.div_ceil(2), 1);
    }

    #[test]
    fn sim07_inhibition_clears_pending_target_and_field() {
        let model = mechanics().unwrap();
        for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
            let motor = motor(fixture).unwrap();
            let state = State::default();
            let mut actuator = Actuator::new(
                fixture,
                Inputs {
                    model: &model,
                    motor: &motor,
                    slew: SLEW_RAD_S2,
                    loads: ExternalLoads::default(),
                    right_loads: ExternalLoads::default(),
                },
                state,
                0,
            )
            .unwrap();
            actuator.authorize(1000).unwrap();
            // The instantaneous rate is zero, but a STEP/ramp is pending.
            assert_eq!(actuator.rate(), 0.0);
            assert!(!actuator.is_inhibited().unwrap());
            actuator.inhibit().unwrap();
            assert!(actuator.is_inhibited().unwrap());
        }
    }

    #[test]
    fn sim08_terminal_verification_checks_actuator_and_demand() {
        let model = mechanics().unwrap();
        let state = State::default();
        for fixture in [Fixture::IdealF1, Fixture::DynamicF6] {
            let gains = Gains {
                kp: Gain::new(1_000_000, 1_000_000),
                ki: Gain::new(8_000_000, 1_000_000),
                kd: Gain::new(10_000, 1_000_000),
            };
            let (mut adapter, _, _, release) = initialize(&model, state, gains, 1).unwrap();
            let motor = motor(fixture).unwrap();
            let mut actuator = Actuator::new(
                fixture,
                Inputs {
                    model: &model,
                    motor: &motor,
                    slew: SLEW_RAD_S2,
                    loads: ExternalLoads::default(),
                    right_loads: ExternalLoads::default(),
                },
                state,
                release,
            )
            .unwrap();

            // A published zero command is still a demand, not inhibition.
            actuator.inhibit().unwrap();
            assert!(actuator.is_inhibited().unwrap());
            assert_eq!(adapter.demand(), Some(VelocityCommand::ZERO));
            assert!(verify_inhibited(&actuator, &adapter).is_err());

            let _ = adapter.inhibit();
            assert_eq!(adapter.demand(), None);
            assert!(verify_inhibited(&actuator, &adapter).is_ok());

            if fixture == Fixture::DynamicF6 {
                // A field enabled at zero rate with no pending STEP.
                actuator.authorize(0).unwrap();
                assert_eq!(actuator.rate(), 0.0);
                assert!(!actuator.is_inhibited().unwrap());
                assert!(verify_inhibited(&actuator, &adapter).is_err());
            }

            // In both fixtures a pending ramp must be rejected even
            // before the causal rate becomes nonzero.
            actuator.authorize(1000).unwrap();
            assert_eq!(actuator.rate(), 0.0);
            assert!(!actuator.is_inhibited().unwrap());
            assert!(verify_inhibited(&actuator, &adapter).is_err());
            actuator.inhibit().unwrap();
            assert!(verify_inhibited(&actuator, &adapter).is_ok());
        }
    }

    #[test]
    fn sim08_contact_guard_and_late_delivery() {
        let contact = run_robust(
            Fixture::DynamicF6,
            2000,
            1,
            3_000_000_000,
            Case::ContactGuard,
        )
        .unwrap();
        assert_eq!(contact.stop, Stop::Contact);
        let last = contact.trace.last().unwrap();
        assert_eq!(last.applied_steps_s, None);
        assert_eq!(last.executed_steps_s, 0.0);
        let late = run_robust(
            Fixture::DynamicF6,
            2000,
            1,
            4_100_000_000,
            Case::LateDelivery,
        )
        .unwrap();
        assert!(matches!(late.stop, Stop::Control(_)));
        assert!(late.duration_ns >= PULSE_START_NS);
        let last = late.trace.last().unwrap();
        assert_eq!(last.applied_steps_s, None);
        assert_eq!(last.executed_steps_s, 0.0);
    }

    #[test]
    fn sim07_replay_observations_and_executed_rate() {
        for (fixture, kp) in [(Fixture::IdealF1, 1_000_000), (Fixture::DynamicF6, 500_000)] {
            let gains = Gains {
                kp: Gain::new(kp, 1_000_000),
                ki: Gain::new(8_000_000, 1_000_000),
                kd: Gain::new(10_000, 1_000_000),
            };
            let trial = run(fixture, gains, 2000, 1, 500_000_000).unwrap();
            assert_eq!(trial.stop, Stop::Horizon);
            assert_eq!(trial.duration_ns, 500_000_000);
            let initial = State {
                pitch_rad: 2_f64.to_radians(),
                ..State::default()
            };
            let (mut adapter, _, arm, release) =
                initialize(&mechanics().unwrap(), initial, gains, 1).unwrap();
            assert_eq!((arm, release), (trial.arm_ns, trial.release_ns));
            let calendar = schedule(1);
            let mut index = 0;
            while calendar.at(index).unwrap().0 <= release {
                index += 1;
            }
            let mut clock = SlewClock::new(
                release,
                MAX_STEPS_S,
                SLEW_RAD_S2 / motor(fixture).unwrap().step_increment_rad(),
            )
            .unwrap();
            let mut applied = 0;
            let mut saturated = 0;
            let mut effort = 0.0;
            let mut demand = 0;
            let mut previous = 0;
            for row in &trial.trace {
                let at = release + row.time_ns;
                while clock.time_ns() < at {
                    let next = clock.next_boundary_ns().unwrap().unwrap_or(at).min(at);
                    clock.advance_to(next).unwrap();
                }
                effort += f64::from(demand).powi(2) * (row.time_ns - previous) as f64 * 1e-9;
                previous = row.time_ns;
                let acquisition = row.observation.map(|observation| {
                    let (due, latency) = calendar.at(index).unwrap();
                    assert_eq!(due, at);
                    index += 1;
                    (observation, latency, false)
                });
                let events = adapter.advance_boundary(at, acquisition).unwrap();
                assert_eq!(events, row.events);
                assert_eq!(adapter.pid_snapshot().copied(), row.pid);
                assert_eq!(
                    adapter.demand().map(|command| command.left_steps_s),
                    row.applied_steps_s
                );
                for event in events {
                    if let Event::Applied(command) = event {
                        demand = common_rate(command).unwrap();
                        clock.authorize(demand);
                        applied += 1;
                        if adapter
                            .pid_snapshot()
                            .map_or(demand.unsigned_abs() == MAX_STEPS_S as u32, |snapshot| {
                                snapshot.saturated
                            })
                        {
                            saturated += 1;
                        }
                    }
                }
                assert!((clock.rate_steps_s() - row.executed_steps_s).abs() < 1e-8);
            }
            effort += f64::from(demand).powi(2) * (trial.duration_ns - previous) as f64 * 1e-9;
            assert_eq!(applied, trial.applied_samples);
            assert_eq!(saturated, trial.saturated_samples);
            assert!((effort - trial.effort_steps2_s).abs() < 1e-6);
        }
    }
}
