//! Nominal causal closed loop. True kinematics are used only by the virtual IMU
//! and diagnostic recorder; motor demand comes only from the production adapter.
use super::{mechanics, motor, schedule, Fixture, Gains, FREQUENCY_HZ, MAX_STEPS_S, SLEW_RAD_S2};
use crate::constraint::{Mode, Reaction};
use crate::control_adapter::{Adapter, Event, Fault};
use crate::drive::Drive;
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
    /// Knot-sampled torque envelope occupancy, diagnostic approximation.
    pub torque_bound_ns: u64,
    pub trace: Vec<Trace>,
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

fn common_rate(command: VelocityCommand) -> Result<i32> {
    if command.left_steps_s != command.right_steps_s {
        return Err("non-planar motor command".into());
    }
    Ok(command.left_steps_s)
}

fn initialize(
    model: &Mechanics,
    state: State,
    gains: Gains,
    seed: u64,
) -> Result<(Adapter, Pipeline, u64, u64)> {
    let calendar = schedule(seed);
    let fixed = held(model, state)?;
    let mut sensor = ClockedSensor::new(sensor::Config::nominal(seed), 0, FREQUENCY_HZ, fixed)?;
    let mut adapter = gains.adapter()?;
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
            if command != VelocityCommand::ZERO {
                return Err("first armed command is not zero".into());
            }
            return Ok((adapter, pipeline, arm_ns, at));
        }
    }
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

fn ideal_plant<'a>(
    clock: &SlewClock,
    model: &'a Mechanics,
    motor: &'a Motor,
    end: u64,
) -> Result<Plant<'a>> {
    let rate = clock.rate_steps_s();
    let dt = (end - clock.time_ns()) as f64 * 1e-9;
    if dt <= 0.0 {
        return Err("nonpositive ideal interval".into());
    }
    let acceleration = ((clock.segment_end_rate(end)? - rate) * motor.step_increment_rad() / dt)
        .clamp(-SLEW_RAD_S2, SLEW_RAD_S2);
    Ok(Plant::Constrained {
        model,
        mode: Mode::Ideal {
            motor,
            enabled: true,
            rate_rad_s: rate * motor.step_increment_rad(),
            acceleration_rad_s2: acceleration,
            slew_limit_rad_s2: SLEW_RAD_S2,
            loads: ExternalLoads::default(),
        },
    })
}

impl Actuator {
    fn new(
        fixture: Fixture,
        model: &Mechanics,
        motor: &Motor,
        state: State,
        at: u64,
    ) -> Result<Self> {
        Ok(match fixture {
            Fixture::IdealF1 => Self::Ideal(SlewClock::new(
                at,
                MAX_STEPS_S,
                SLEW_RAD_S2 / motor.step_increment_rad(),
            )?),
            Fixture::DynamicF6 => {
                let mut drive =
                    Drive::synchronized_slewed(model, motor, state, at, MAX_STEPS_S, SLEW_RAD_S2)?;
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

    fn point(&mut self, model: &Mechanics, motor: &Motor, state: State, at: u64) -> Result<Point> {
        match self {
            Self::Ideal(clock) => {
                let end = clock
                    .next_boundary_ns()?
                    .unwrap_or(u64::MAX)
                    .min(at + KNOT_NS);
                Ok(ideal_plant(clock, model, motor, end)?.evaluate(state)?)
            }
            Self::Dynamic(drive) => Ok(drive
                .advance_to(
                    model,
                    motor,
                    at,
                    ExternalLoads::default(),
                    Limits::default(),
                )?
                .sample),
        }
    }

    fn advance(
        &mut self,
        model: &Mechanics,
        motor: &Motor,
        state: State,
        start: u64,
        end: u64,
        inhibit: bool,
    ) -> Result<Segment> {
        match self {
            Self::Ideal(clock) => {
                let report = integrator::advance(
                    ideal_plant(clock, model, motor, end)?,
                    state,
                    start,
                    end,
                    Limits::default(),
                )?;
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
                let right = self.point(model, motor, report.state, end)?;
                Ok(Segment {
                    state: report.state,
                    time_ns: end,
                    left: report.sample,
                    right,
                    stop,
                })
            }
            Self::Dynamic(drive) => {
                let report = if inhibit {
                    drive.advance_to_inhibit(
                        model,
                        motor,
                        end,
                        ExternalLoads::default(),
                        Limits::default(),
                    )?
                } else {
                    drive.advance_to(
                        model,
                        motor,
                        end,
                        ExternalLoads::default(),
                        Limits::default(),
                    )?
                };
                let stop = if report.termination.is_some() {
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
                    right: report.sample,
                    stop,
                })
            }
        }
    }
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
    if horizon_ns == 0 || horizon_ns > super::HORIZON_NS || angle_mdeg.unsigned_abs() > 30_000 {
        return Err("invalid nominal trial".into());
    }
    let model = mechanics()?;
    let motor = motor(fixture)?;
    let mut state = State {
        pitch_rad: (f64::from(angle_mdeg) / 1000.0).to_radians(),
        ..State::default()
    };
    let (mut adapter, mut pipeline, arm_ns, release_ns) = initialize(&model, state, gains, seed)?;
    let mut actuator = Actuator::new(fixture, &model, &motor, state, release_ns)?;
    let point = actuator.point(&model, &motor, state, release_ns)?;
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
    };
    let mut rms_integral = 0.0;
    let mut rms_duration = 0.0;
    while at < end {
        let next = pipeline
            .next_event_ns(&adapter)?
            .min(actuator.next_boundary()?.unwrap_or(u64::MAX))
            .min(at + KNOT_NS)
            .min(end);
        if next <= at {
            return Err("nonprogressing event calendar".into());
        }
        let watchdog = adapter
            .watchdog_deadline_ns()?
            .is_some_and(|deadline| deadline == next);
        let demand = adapter.demand().map(common_rate).transpose()?.unwrap_or(0);
        let initial_rate = actuator.rate();
        let segment = actuator.advance(&model, &motor, state, at, next, watchdog)?;
        let interval_ns = segment.time_ns - at;
        let dt = interval_ns as f64 * 1e-9;
        if demand.unsigned_abs() == MAX_STEPS_S as u32 {
            result.speed_bound_ns += interval_ns;
        }
        if (initial_rate - f64::from(demand)).abs() > 1e-9 {
            result.slew_bound_ns += interval_ns;
        }
        if torque_bound(segment.left) {
            result.torque_bound_ns += interval_ns;
        }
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
        if elapsed > 2_000_000_000 {
            let included = (elapsed - 2_000_000_000) as f64 * 1e-9;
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
            if stop == Stop::Slip {
                actuator.inhibit()?;
            }
            result.stop = stop;
            result.trace.push(Trace {
                time_ns: elapsed,
                truth: state,
                observation: None,
                events,
                applied_steps_s: None,
                executed_steps_s: 0.0,
                pid: None,
            });
            break;
        }
        let (observation, events) = pipeline.advance_to(
            &mut adapter,
            at,
            truth(&model, state, segment.left)?,
            truth(&model, state, segment.right)?,
            false,
        )?;
        if let Some(fault) = adapter.fault() {
            actuator.inhibit()?;
            result.stop = Stop::Control(fault);
            result.trace.push(Trace {
                time_ns: elapsed,
                truth: state,
                observation,
                events,
                applied_steps_s: None,
                executed_steps_s: 0.0,
                pid: None,
            });
            break;
        }
        let applied = adapter.demand().map(common_rate).transpose()?;
        if events.iter().any(|e| matches!(e, Event::Applied(_))) {
            let rate = applied.ok_or("applied command unavailable")?;
            actuator.authorize(rate)?;
            pipeline.replace_truth(truth(
                &model,
                state,
                actuator.point(&model, &motor, state, at)?,
            )?)?;
            result.applied_samples += 1;
            if adapter
                .pid_snapshot()
                .map_or(rate.unsigned_abs() == MAX_STEPS_S as u32, |p| p.saturated)
            {
                result.saturated_samples += 1;
            }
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
    if rms_duration > 0.0 {
        result.rms_after_two_s_deg = Some((rms_integral / rms_duration).sqrt());
    }
    Ok(result)
}
