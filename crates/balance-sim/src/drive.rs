//! Causal common-mode STEP/plant execution, with constant-rate or slewed
//! authorization. Controller transport and ideal/jam constraints are separate.
use crate::clock::{self, PulseClock, StepEdge, Synchronism};
use crate::integrator::{self, Limits, Plant, Point, Termination};
use crate::mechanics::{Mechanics, State};
use crate::motor::{self, ExternalLoads, Motor, PulsePhase, YawConstraint};
use crate::slew::SlewClock;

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

// Keep the three terminal predicates independently testable, including
// inconsistent clock observations. Retain short-circuit evaluation of
// the fallible clock query when the field or rate already rejects inhibition.
pub(crate) fn inhibition_complete(
    enabled: bool,
    rate: f64,
    next_boundary: impl FnOnce() -> Result<Option<u64>, clock::Error>,
) -> Result<bool, clock::Error> {
    Ok(!enabled && rate == 0.0 && next_boundary()?.is_none())
}

#[derive(Clone, Copy, Debug)]
enum DriveClock {
    Constant(PulseClock),
    Slewed(SlewClock),
}

impl DriveClock {
    fn time_ns(self) -> u64 {
        match self {
            Self::Constant(c) => c.time_ns(),
            Self::Slewed(c) => c.time_ns(),
        }
    }

    fn rate(self) -> f64 {
        match self {
            Self::Constant(c) => f64::from(c.rate()),
            Self::Slewed(c) => c.rate_steps_s(),
        }
    }

    fn authorize(&mut self, rate: i32) -> bool {
        match self {
            Self::Constant(c) => c.authorize(rate),
            Self::Slewed(c) => c.authorize(rate),
        }
    }

    fn disable(&mut self) {
        match self {
            Self::Constant(c) => c.disable(),
            Self::Slewed(c) => c.disable(),
        }
    }

    fn next_boundary(self) -> Result<Option<u64>, clock::Error> {
        match self {
            Self::Constant(c) => c.next_edge_ns(),
            Self::Slewed(c) => c.next_boundary_ns(),
        }
    }

    fn advance_to(&mut self, time: u64) -> Result<Option<StepEdge>, clock::Error> {
        match self {
            Self::Constant(c) => c.advance_to(time),
            Self::Slewed(c) => c.advance_to(time),
        }
    }

    fn inhibit_at(&mut self, time: u64) -> Result<(), clock::Error> {
        match self {
            Self::Constant(c) => c.inhibit_at(time),
            Self::Slewed(c) => c.inhibit_at(time),
        }
    }

    fn end_rate(self, time: u64) -> Result<f64, clock::Error> {
        match self {
            Self::Constant(c) => Ok(f64::from(c.rate())),
            Self::Slewed(c) => c.segment_end_rate(time),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Drive {
    state: State,
    clock: DriveClock,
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
    /// Limit immediately before any coincident STEP or inhibit.
    pub left_sample: Point,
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
            clock: DriveClock::Constant(PulseClock::new(time_ns, max_steps_s)?),
            phase: motor.synchronized_phase(rotor)?,
            tracker: Synchronism::synchronized(time_ns),
            enabled: false,
            stopped: false,
        })
    }

    /// Initialize with a causal mechanical slew bound in rad/s².
    pub fn synchronized_slewed(
        model: &Mechanics,
        motor: &Motor,
        state: State,
        time_ns: u64,
        max_steps_s: i32,
        acceleration_rad_s2: f64,
    ) -> Result<Self, Error> {
        let mut drive = Self::synchronized(model, motor, state, time_ns, max_steps_s)?;
        drive.clock = DriveClock::Slewed(SlewClock::new(
            time_ns,
            max_steps_s,
            acceleration_rad_s2 / motor.step_increment_rad(),
        )?);
        Ok(drive)
    }

    /// The causal rate, not the requested target.
    pub fn rate_steps_s(&self) -> f64 {
        self.clock.rate()
    }

    /// True only when the field is disabled and the STEP clock is quiescent.
    /// A synchronism warning deadline is not a pending STEP.
    pub fn is_inhibited(&self) -> Result<bool, Error> {
        Ok(inhibition_complete(
            self.enabled,
            self.clock.rate(),
            || self.clock.next_boundary(),
        )?)
    }

    pub const fn count(&self) -> i64 {
        self.phase.count()
    }

    pub fn time_ns(&self) -> u64 {
        self.clock.time_ns()
    }

    /// Earliest STEP, slew knot or synchronism deadline, for a coupled sensor clock.
    pub fn next_boundary_ns(&self) -> Result<Option<u64>, Error> {
        Ok(self
            .clock
            .next_boundary()?
            .into_iter()
            .chain(self.tracker.warning_deadline_ns()?)
            .min())
    }

    pub const fn synchronism(&self) -> Synchronism {
        self.tracker
    }

    /// Authorize a rate target (slewed mode) or an already-limited rate
    /// (constant mode). No resynchronization or retroactive STEP.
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

    fn plant<'a>(&self, model: &'a Mechanics, motor: &'a Motor, loads: ExternalLoads) -> Plant<'a> {
        let rate = self.clock.rate() * motor.step_increment_rad();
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
        self.advance_internal(model, motor, end_ns, loads, limits, false)
    }

    /// Advance using previous inputs, then inhibit before a coincident STEP.
    /// No earlier pulse is lost, and no new pulse is permitted at the boundary.
    pub fn advance_to_inhibit(
        &mut self,
        model: &Mechanics,
        motor: &Motor,
        end_ns: u64,
        loads: ExternalLoads,
        limits: Limits,
    ) -> Result<Report, Error> {
        self.advance_internal(model, motor, end_ns, loads, limits, true)
    }

    fn advance_internal(
        &mut self,
        model: &Mechanics,
        motor: &Motor,
        end_ns: u64,
        loads: ExternalLoads,
        limits: Limits,
        inhibit: bool,
    ) -> Result<Report, Error> {
        if self.stopped {
            return Err(Error::Stopped);
        }
        if end_ns < self.time_ns() {
            return Err(clock::Error::TimeRegression.into());
        }
        let mut next = *self;
        let initial_point = next.plant(model, motor, loads).evaluate(next.state)?;
        let mut report = Report {
            time_ns: next.time_ns(),
            state: next.state,
            sample: initial_point,
            left_sample: initial_point,
            work_j: 0.0,
            trials: 0,
            step_edges: 0,
            termination: None,
        };
        let phase = report.sample.motors.ok_or(Error::NonfiniteCalculation)?[0].phase;
        next.tracker.observe(next.time_ns(), phase)?;
        loop {
            let time = next.time_ns();
            if !report.sample.mechanics.contact.status.is_supported() {
                report.termination = Some(Termination {
                    first_unsupported_ns: time,
                    contact: report.sample.mechanics.contact,
                });
                next.clock.disable();
                next.enabled = false;
                next.stopped = true;
                break;
            }
            if time == end_ns {
                if inhibit && next.enabled {
                    next.clock.inhibit_at(time)?;
                    next.enabled = false;
                    report.sample = next.plant(model, motor, loads).evaluate(next.state)?;
                    if !report.sample.mechanics.contact.status.is_supported() {
                        report.termination = Some(Termination {
                            first_unsupported_ns: time,
                            contact: report.sample.mechanics.contact,
                        });
                        next.stopped = true;
                    }
                }
                break;
            }
            let mut boundary = end_ns;
            if let Some(edge) = next.clock.next_boundary()? {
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
            let segment = integrator::advance_rate_ramp(
                next.plant(model, motor, loads),
                next.state,
                time,
                boundary,
                next.clock.end_rate(boundary)? * motor.step_increment_rad(),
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
            report.left_sample = segment.sample;
            if segment.termination.is_some() {
                report.termination = segment.termination;
                next.clock.inhibit_at(segment.time_ns)?;
                next.enabled = false;
                next.stopped = true;
                break;
            }
            if inhibit && boundary == end_ns {
                next.clock.inhibit_at(boundary)?;
                next.enabled = false;
                report.sample = next.plant(model, motor, loads).evaluate(next.state)?;
                let phase = report.sample.motors.ok_or(Error::NonfiniteCalculation)?[0].phase;
                next.tracker.observe(boundary, phase)?;
            } else if let Some(edge) = next.clock.advance_to(boundary)? {
                // The clock has already authorized the edge by integrating
                // signed phase, including edges exactly at a zero-rate knot.
                // The post-knot rate is the next interval's motor input.
                next.phase
                    .apply_executed_step(edge.direction, next.enabled)?;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim08_inhibition_predicates_are_independent() {
        for (enabled, rate, boundary, expected) in [
            (false, 0.0, None, true),
            (false, 0.0, Some(1), false),
            (false, 1.0, None, false),
            (false, 1.0, Some(1), false),
            (false, -1.0, None, false),
            (false, -1.0, Some(1), false),
            (true, 0.0, None, false),
            (true, 0.0, Some(1), false),
            (true, 1.0, None, false),
            (true, 1.0, Some(1), false),
            (true, -1.0, None, false),
            (true, -1.0, Some(1), false),
        ] {
            assert_eq!(
                inhibition_complete(enabled, rate, || Ok(boundary)).unwrap(),
                expected
            );
        }
        // Preserve the original short-circuit/error semantics.
        assert!(!inhibition_complete(true, 0.0, || Err(clock::Error::Overflow)).unwrap());
        assert!(!inhibition_complete(false, 1.0, || Err(clock::Error::Overflow)).unwrap());
        assert_eq!(
            inhibition_complete(false, 0.0, || Err(clock::Error::Overflow)),
            Err(clock::Error::Overflow)
        );
    }
}
