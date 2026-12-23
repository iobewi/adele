//! Causal common-mode STEP/plant execution over authorized constant-rate
//! segments. Rate slew, controller transport and ideal/jam constraints are
//! intentionally separate from this initial SIM-04 component.
use crate::clock::{self, PulseClock, Synchronism};
use crate::integrator::{self, Limits, Plant, Point, Termination};
use crate::mechanics::{Mechanics, State};
use crate::motor::{self, ExternalLoads, Motor, PulsePhase, YawConstraint};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    Clock(clock::Error),
    Integration(integrator::Error),
    Motor(motor::Error),
    NonfiniteCalculation,
    Stopped,
}

impl From<clock::Error> for Error {
    fn from(error: clock::Error) -> Self {
        Self::Clock(error)
    }
}

impl From<integrator::Error> for Error {
    fn from(error: integrator::Error) -> Self {
        Self::Integration(error)
    }
}

impl From<motor::Error> for Error {
    fn from(error: motor::Error) -> Self {
        Self::Motor(error)
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "drive error: {self:?}")
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Copy, Debug)]
pub struct Drive {
    state: State,
    clock: PulseClock,
    phase: PulsePhase,
    tracker: Synchronism,
    enabled: bool,
    stopped: bool,
}

/// Segment result. A termination carries the invalid side of the bracket
/// separately; the physical state remains the last supported sample.
#[derive(Clone, Copy, Debug)]
pub struct Report {
    pub time_ns: u64,
    pub state: State,
    pub sample: Point,
    pub work_j: f64,
    pub trials: u32,
    pub step_edges: u32,
    pub termination: Option<Termination>,
}

impl Drive {
    /// Explicit synchronized initialization at an independently supplied state.
    pub fn synchronized(
        model: &Mechanics,
        motor: &Motor,
        state: State,
        time_ns: u64,
        max_steps_s: i32,
    ) -> Result<Self, Error> {
        let rotor = state.position_m / model.parameters().wheel_radius_m.value - state.pitch_rad;
        Ok(Self {
            state,
            clock: PulseClock::new(time_ns, max_steps_s)?,
            phase: motor.synchronized_phase(rotor)?,
            tracker: Synchronism::synchronized(time_ns),
            enabled: false,
            stopped: false,
        })
    }

    pub const fn count(&self) -> i64 {
        self.phase.count()
    }

    pub const fn time_ns(&self) -> u64 {
        self.clock.time_ns()
    }

    pub const fn synchronism(&self) -> Synchronism {
        self.tracker
    }

    /// The caller authorizes the already slew-limited rate at the present
    /// timestamp. No autosynchronization, command renewal or retroactive STEP.
    pub fn authorize(&mut self, enabled: bool, rate_steps_s: i32) -> Result<bool, Error> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        self.enabled = enabled;
        if enabled {
            Ok(self.clock.authorize(rate_steps_s))
        } else {
            self.clock.disable();
            Ok(rate_steps_s != 0)
        }
    }

    fn plant<'a>(
        &self,
        model: &'a Mechanics,
        motor: &'a Motor,
        loads: ExternalLoads,
    ) -> Plant<'a> {
        let rate = f64::from(self.clock.rate()) * motor.step_increment_rad();
        Plant::Steppers {
            model,
            motors: [motor; 2],
            commands: [self.phase.command(self.enabled, rate); 2],
            loads,
            yaw: YawConstraint::None,
        }
    }

    /// Integrate to the next requested absolute timestamp. STEP edges
    /// are applied only after advancing to their timestamp using old inputs.
    /// On an error this call is transactional; normal contact termination
    /// is returned as a successful diagnostic result with a stopped drive.
    pub fn advance_to(
        &mut self,
        model: &Mechanics,
        motor: &Motor,
        end_ns: u64,
        loads: ExternalLoads,
        limits: Limits,
    ) -> Result<Report, Error> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        if end_ns < self.time_ns() {
            return Err(clock::Error::TimeRegression.into());
        }
        let mut next = *self;
        let mut report = Report {
            time_ns: next.time_ns(),
            state: next.state,
            sample: next.plant(model, motor, loads).evaluate(next.state)?,
            work_j: 0.0,
            trials: 0,
            step_edges: 0,
            termination: None,
        };
        loop {
            let time = next.time_ns();
            if !report.sample.mechanics.contact.status.is_supported() {
                report.termination = Some(Termination {
                    first_unsupported_ns: time,
                    contact: report.sample.mechanics.contact,
                });
                next.stopped = true;
                break;
            }
            if time == end_ns {
                break;
            }
            let mut boundary = end_ns;
            if let Some(edge) = next.clock.next_edge_ns()? {
                boundary = boundary.min(edge);
            }
            if let Some(expiry) = next.tracker.warning_deadline_ns()? {
                boundary = boundary.min(expiry);
            }
            if boundary <= time {
                return Err(Error::NonfiniteCalculation);
            }
            let remaining = limits.max_trials - report.trials;
            if remaining == 0 {
                return Err(integrator::Error::TrialBudget.into());
            }
            let segment = integrator::advance(
                next.plant(model, motor, loads),
                next.state,
                time,
                boundary,
                Limits {
                    max_trials: remaining,
                    ..limits
                },
            )?;
            report.trials += segment.trials;
            report.work_j += segment.work_j;
            if !report.work_j.is_finite() {
                return Err(Error::NonfiniteCalculation);
            }
            for event in segment.motor_events {
                next.tracker.observe(event.time_ns, event.after[0])?;
            }
            let phase = segment.sample.motors.ok_or(Error::NonfiniteCalculation)?[0].phase;
            next.tracker.observe(segment.time_ns, phase)?;
            next.state = segment.state;
            report.state = segment.state;
            report.time_ns = segment.time_ns;
            report.sample = segment.sample;
            if segment.termination.is_some() {
                report.termination = segment.termination;
                next.clock.advance_to(segment.time_ns)?;
                next.stopped = true;
                break;
            }
            if let Some(edge) = next.clock.advance_to(boundary)? {
                let rate = f64::from(next.clock.rate()) * motor.step_increment_rad();
                next.phase.step(edge.direction, next.enabled, rate)?;
                report.step_edges += 1;
                report.sample = next.plant(model, motor, loads).evaluate(next.state)?;
                let phase = report.sample.motors.ok_or(Error::NonfiniteCalculation)?[0].phase;
                next.tracker.observe(boundary, phase)?;
            }
        }
        *self = next;
        Ok(report)
    }
}
