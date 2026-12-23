//! Host-only causal event scheduler. Scripted observations/results are
//! timing fixtures; the real IMU/controller adapter belongs to SIM-05/06.
use crate::drive::{self, Drive};
use crate::integrator::Limits;
use crate::mechanics::Mechanics;
use crate::motor::{ExternalLoads, Motor};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const SOFTWARE_BUDGET_US: u64 = 250;
const GYRO_LIMIT_US: u64 = 500_000;
const NS_PER_US: u64 = 1_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub min_interval_us: u64,
    pub max_interval_us: u64,
    pub max_age_us: u64,
}

impl Default for Timing {
    fn default() -> Self {
        Self {
            min_interval_us: 1_000,
            max_interval_us: 5_000,
            max_age_us: 7_000,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    ExternalInhibit,
    Contact,
    ClockRegression,
    GyroOnlyTimeout,
    StaleEstimate,
    EstimatorDeadline,
    ControlDeadline,
    BadSampleInterval,
    InvalidObservation,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    InvalidConfiguration,
    InvalidPlan,
    DuplicateAcquisition,
    TimeRegression,
    Overflow,
    QueueBudget,
    Drive(drive::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "scheduler error: {self:?}")
    }
}
impl std::error::Error for Error {}
impl From<drive::Error> for Error {
    fn from(error: drive::Error) -> Self {
        Self::Drive(error)
    }
}

/// Scripted result, not a sensor sample or the production PID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Missing,
    Dropped,
    Invalid,
    Accepted {
        rate_steps_s: i32,
        gyro_origin_us: Option<u64>,
    },
}

/// All delays are absolute offsets from acquisition (delivery) or callback
/// entry (projection/completion). Transport starts at successful completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Observation {
    pub delivery_delay_ns: u64,
    pub projection_delay_ns: u64,
    pub completion_delay_ns: u64,
    pub transport_delay_ns: u64,
    pub outcome: Outcome,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Inhibited(Fault),
    Disturbance {
        axle_force_n: f64,
        body_moment_nm: f64,
    },
    Acquired,
    Missing,
    Delivered {
        acquisition_ns: u64,
    },
    Entry {
        acquisition_ns: u64,
    },
    Projection,
    Completion,
    SerialWatchdog,
    Dropped,
    Accepted,
    Applied {
        rate_steps_s: i32,
    },
    Suppressed,
    /// Delivered observation discarded before entering the serial pipeline.
    SuppressedObservation {
        acquisition_ns: u64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Event {
    pub time_ns: u64,
    pub kind: Kind,
}

#[derive(Clone, Copy, Debug)]
struct Ticket {
    acquired: u64,
    plan: Observation,
}

#[derive(Clone, Copy, Debug)]
struct Active {
    ticket: Ticket,
    entry: u64,
}

#[derive(Clone, Copy, Debug)]
enum Action {
    Inhibit,
    Disturbance(ExternalLoads),
    Acquire(Observation),
    Deliver(Ticket),
    Projection,
    Completion,
    Transport { generation: u64, rate: i32 },
}

impl Action {
    fn priority(self) -> u8 {
        match self {
            Self::Inhibit => 0,
            Self::Disturbance(_) => 1,
            Self::Acquire(_) => 2,
            Self::Deliver(_) => 3,
            Self::Projection => 4,
            Self::Completion => 5,
            Self::Transport { .. } => 6,
        }
    }
}

fn add(a: u64, b: u64) -> Result<u64, Error> {
    a.checked_add(b).ok_or(Error::Overflow)
}

fn tick(us: u64) -> Result<u64, Error> {
    us.checked_mul(NS_PER_US).ok_or(Error::Overflow)
}

/// Motor authorization gate. The anchor is an accepted acquisition
/// timestamp, never a delivery/completion timestamp. Freshness equality
/// is permitted; gyro episode equality is already expired.
#[derive(Clone, Copy, Debug)]
struct Gate {
    timing: Timing,
    anchor_us: u64,
    gyro_origin_us: Option<u64>,
    fault: Option<Fault>,
    generation: u64,
    demand: Option<i32>,
}

impl Gate {
    fn check_age(self, sample_us: u64, now_us: u64) -> Result<(), Fault> {
        let age = now_us
            .checked_sub(sample_us)
            .ok_or(Fault::ClockRegression)?;
        if age > self.timing.max_age_us {
            Err(Fault::StaleEstimate)
        } else {
            Ok(())
        }
    }

    fn check_episode(origin: Option<u64>, now_us: u64) -> Result<(), Fault> {
        if let Some(origin) = origin {
            if now_us.checked_sub(origin).ok_or(Fault::ClockRegression)? >= GYRO_LIMIT_US {
                return Err(Fault::GyroOnlyTimeout);
            }
        }
        Ok(())
    }

    fn check(self, now_ns: u64) -> Result<(), Fault> {
        let now_us = now_ns / NS_PER_US;
        if let Some(fault) = self.fault {
            return Err(fault);
        }
        Self::check_episode(self.gyro_origin_us, now_us)?;
        self.check_age(self.anchor_us, now_us)
    }

    fn deadline(self) -> Result<Option<u64>, Error> {
        if self.fault.is_some() {
            return Ok(None);
        }
        let age = tick(add(add(self.anchor_us, self.timing.max_age_us)?, 1)?)?;
        let gyro = self
            .gyro_origin_us
            .map(|origin| add(origin, GYRO_LIMIT_US).and_then(tick))
            .transpose()?;
        Ok(Some(gyro.map_or(age, |g| g.min(age))))
    }
}

/// One explicit, already-armed synthetic episode. A fresh scheduler and
/// independently initialized drive are required for reset; no late result
/// can clear the latch. Queue and active callback state are private.
#[derive(Clone, Debug)]
pub struct Scheduler {
    now_ns: u64,
    closed_tick: bool,
    queue: BTreeMap<(u64, u8, u64), Action>,
    acquisitions: BTreeSet<u64>,
    waiting: VecDeque<Ticket>,
    active: Option<Active>,
    sequence: u64,
    max_pending: usize,
    gate: Gate,
    loads: ExternalLoads,
}

impl Scheduler {
    pub fn armed(
        now_ns: u64,
        anchor_us: u64,
        timing: Timing,
        max_pending: usize,
    ) -> Result<Self, Error> {
        if !(500..=10_000).contains(&timing.min_interval_us)
            || timing.max_interval_us < timing.min_interval_us
            || timing.max_age_us < timing.max_interval_us
            || timing.max_age_us > 10_000
            || max_pending == 0
        {
            return Err(Error::InvalidConfiguration);
        }
        let gate = Gate {
            timing,
            anchor_us,
            gyro_origin_us: None,
            fault: None,
            generation: 0,
            demand: None,
        };
        gate.check(now_ns)
            .map_err(|_| Error::InvalidConfiguration)?;
        gate.deadline()?;
        Ok(Self {
            now_ns,
            closed_tick: false,
            queue: BTreeMap::new(),
            acquisitions: BTreeSet::new(),
            waiting: VecDeque::new(),
            active: None,
            sequence: 0,
            max_pending,
            gate,
            loads: ExternalLoads::default(),
        })
    }

    pub const fn time_ns(&self) -> u64 {
        self.now_ns
    }
    pub const fn fault(&self) -> Option<Fault> {
        self.gate.fault
    }
    pub const fn demand(&self) -> Option<i32> {
        self.gate.demand
    }
    pub const fn loads(&self) -> ExternalLoads {
        self.loads
    }

    fn external_time(&self, at: u64) -> Result<(), Error> {
        if at < self.now_ns || (at == self.now_ns && self.closed_tick) {
            Err(Error::TimeRegression)
        } else {
            Ok(())
        }
    }

    fn enqueue(&mut self, time: u64, action: Action) -> Result<(), Error> {
        if time < self.now_ns {
            return Err(Error::TimeRegression);
        }
        if self.queue.len() + self.waiting.len() >= self.max_pending {
            return Err(Error::QueueBudget);
        }
        let sequence = self.sequence.checked_add(1).ok_or(Error::Overflow)?;
        self.queue
            .insert((time, action.priority(), sequence), action);
        self.sequence = sequence;
        Ok(())
    }

    pub fn schedule_observation(&mut self, at: u64, plan: Observation) -> Result<(), Error> {
        self.external_time(at)?;
        if plan.projection_delay_ns > plan.completion_delay_ns {
            return Err(Error::InvalidPlan);
        }
        add(
            add(add(at, plan.delivery_delay_ns)?, plan.completion_delay_ns)?,
            plan.transport_delay_ns,
        )?;
        if self.acquisitions.contains(&at) {
            return Err(Error::DuplicateAcquisition);
        }
        self.enqueue(at, Action::Acquire(plan))?;
        self.acquisitions.insert(at);
        Ok(())
    }

    pub fn schedule_inhibit(&mut self, at: u64) -> Result<(), Error> {
        self.external_time(at)?;
        self.enqueue(at, Action::Inhibit)
    }

    pub fn schedule_disturbance(&mut self, at: u64, loads: ExternalLoads) -> Result<(), Error> {
        self.external_time(at)?;
        if !loads.axle_force_n.is_finite() || !loads.body_moment_nm.is_finite() {
            return Err(Error::InvalidPlan);
        }
        self.enqueue(at, Action::Disturbance(loads))
    }

    pub fn next_event_ns(&self) -> Result<Option<u64>, Error> {
        let queued = self.queue.first_key_value().map(|(key, _)| key.0);
        let deadline = self.gate.deadline()?;
        Ok(match (queued, deadline) {
            (Some(q), Some(d)) => Some(q.min(d)),
            (Some(q), None) => Some(q),
            (None, d) => d,
        })
    }

    fn log(&self, events: &mut Vec<Event>, kind: Kind) {
        events.push(Event {
            time_ns: self.now_ns,
            kind,
        });
    }

    fn latch(&mut self, fault: Fault, events: &mut Vec<Event>) {
        if self.gate.fault.is_none() {
            self.gate.fault = Some(fault);
            self.gate.demand = None;
            self.log(events, Kind::Inhibited(fault));
            while let Some(ticket) = self.waiting.pop_front() {
                self.log(
                    events,
                    Kind::SuppressedObservation {
                        acquisition_ns: ticket.acquired,
                    },
                );
            }
        }
    }

    fn start_next(&mut self, events: &mut Vec<Event>) -> Result<(), Error> {
        if self.active.is_some() || self.gate.fault.is_some() {
            return Ok(());
        }
        if let Some(ticket) = self.waiting.pop_front() {
            self.log(
                events,
                Kind::Entry {
                    acquisition_ns: ticket.acquired,
                },
            );
            if ticket.plan.outcome == Outcome::Invalid {
                self.latch(Fault::InvalidObservation, events);
                self.log(events, Kind::SerialWatchdog);
            } else {
                let projection = add(self.now_ns, ticket.plan.projection_delay_ns)?;
                self.enqueue(projection, Action::Projection)?;
                self.active = Some(Active {
                    ticket,
                    entry: self.now_ns,
                });
            }
        }
        Ok(())
    }

    fn finish(&mut self, events: &mut Vec<Event>) -> Result<(), Error> {
        self.active = None;
        self.log(events, Kind::SerialWatchdog);
        self.start_next(events)
    }

    fn projection(&mut self, events: &mut Vec<Event>) -> Result<(), Error> {
        let active = self.active.ok_or(Error::InvalidPlan)?;
        self.log(events, Kind::Projection);
        if self.gate.fault.is_some() {
            self.log(events, Kind::Suppressed);
            return self.finish(events);
        }
        let now_us = self.now_ns / NS_PER_US;
        if now_us - active.entry / NS_PER_US > SOFTWARE_BUDGET_US {
            self.latch(Fault::EstimatorDeadline, events);
            return self.finish(events);
        }
        match active.ticket.plan.outcome {
            Outcome::Dropped => {
                self.log(events, Kind::Dropped);
                self.finish(events)
            }
            Outcome::Accepted { gyro_origin_us, .. } => {
                let sample_us = active.ticket.acquired / NS_PER_US;
                let check = self.gate.check_age(sample_us, now_us).and_then(|()| {
                    let dt = sample_us
                        .checked_sub(self.gate.anchor_us)
                        .ok_or(Fault::ClockRegression)?;
                    if dt < self.gate.timing.min_interval_us
                        || dt > self.gate.timing.max_interval_us
                    {
                        return Err(Fault::BadSampleInterval);
                    }
                    if let (Some(old), Some(new)) = (self.gate.gyro_origin_us, gyro_origin_us) {
                        if old != new {
                            return Err(Fault::InvalidObservation);
                        }
                    }
                    Gate::check_episode(gyro_origin_us, now_us)
                });
                if let Err(fault) = check {
                    self.latch(fault, events);
                    return self.finish(events);
                }
                self.enqueue(
                    add(active.entry, active.ticket.plan.completion_delay_ns)?,
                    Action::Completion,
                )
            }
            _ => Err(Error::InvalidPlan),
        }
    }

    fn completion(&mut self, events: &mut Vec<Event>) -> Result<(), Error> {
        let active = self.active.ok_or(Error::InvalidPlan)?;
        self.log(events, Kind::Completion);
        if self.gate.fault.is_some() {
            self.log(events, Kind::Suppressed);
            return self.finish(events);
        }
        let Outcome::Accepted {
            rate_steps_s,
            gyro_origin_us,
        } = active.ticket.plan.outcome
        else {
            return Err(Error::InvalidPlan);
        };
        let sample_us = active.ticket.acquired / NS_PER_US;
        let now_us = self.now_ns / NS_PER_US;
        let check = self
            .gate
            .check_age(sample_us, now_us)
            .and_then(|()| Gate::check_episode(gyro_origin_us, now_us))
            .and_then(|()| {
                if now_us - active.entry / NS_PER_US > SOFTWARE_BUDGET_US {
                    Err(Fault::ControlDeadline)
                } else {
                    Ok(())
                }
            });
        if let Err(fault) = check {
            self.latch(fault, events);
        } else {
            let generation = self.gate.generation.checked_add(1).ok_or(Error::Overflow)?;
            let due = add(self.now_ns, active.ticket.plan.transport_delay_ns)?;
            self.enqueue(
                due,
                Action::Transport {
                    generation,
                    rate: rate_steps_s,
                },
            )?;
            self.gate.anchor_us = sample_us;
            self.gate.gyro_origin_us = gyro_origin_us;
            self.gate.generation = generation;
            self.gate.deadline()?;
            self.log(events, Kind::Accepted);
        }
        self.finish(events)
    }

    fn process(&mut self, action: Action, events: &mut Vec<Event>) -> Result<(), Error> {
        match action {
            Action::Inhibit => self.latch(Fault::ExternalInhibit, events),
            Action::Disturbance(loads) => {
                self.loads = loads;
                self.log(
                    events,
                    Kind::Disturbance {
                        axle_force_n: loads.axle_force_n,
                        body_moment_nm: loads.body_moment_nm,
                    },
                );
            }
            Action::Acquire(plan) => {
                self.acquisitions.remove(&self.now_ns);
                self.log(events, Kind::Acquired);
                if plan.outcome == Outcome::Missing {
                    self.log(events, Kind::Missing);
                } else {
                    self.enqueue(
                        add(self.now_ns, plan.delivery_delay_ns)?,
                        Action::Deliver(Ticket {
                            acquired: self.now_ns,
                            plan,
                        }),
                    )?;
                }
            }
            Action::Deliver(ticket) => {
                self.log(
                    events,
                    Kind::Delivered {
                        acquisition_ns: ticket.acquired,
                    },
                );
                if self.gate.fault.is_none() {
                    self.waiting.push_back(ticket);
                    self.start_next(events)?;
                } else {
                    self.log(events, Kind::Suppressed);
                }
            }
            Action::Projection => self.projection(events)?,
            Action::Completion => self.completion(events)?,
            Action::Transport { generation, rate } => {
                if self.gate.fault.is_some() || generation != self.gate.generation {
                    self.log(events, Kind::Suppressed);
                } else {
                    self.gate.demand = Some(rate);
                    self.log(events, Kind::Applied { rate_steps_s: rate });
                }
            }
        }
        Ok(())
    }

    fn inhibit_due(&self, at: u64) -> Result<bool, Error> {
        Ok(self.gate.fault.is_some()
            || self.gate.deadline()?.is_some_and(|t| t <= at)
            || self
                .queue
                .range((at, 0, 0)..=(at, 0, u64::MAX))
                .next()
                .is_some())
    }

    fn advance_inner(&mut self, at: u64) -> Result<Vec<Event>, Error> {
        if at < self.now_ns || self.next_event_ns()?.is_some_and(|t| t < at) {
            return Err(Error::TimeRegression);
        }
        // External watchdog is always checked before any queued action.
        self.now_ns = at;
        self.closed_tick = true;
        let mut events = Vec::new();
        if let Err(fault) = self.gate.check(at) {
            self.latch(fault, &mut events);
        }
        while self
            .queue
            .first_key_value()
            .is_some_and(|(key, _)| key.0 == at)
        {
            let (_, action) = self.queue.pop_first().ok_or(Error::InvalidPlan)?;
            self.process(action, &mut events)?;
        }
        Ok(events)
    }

    /// Advance to the next event or earlier horizon. Reject skipped events.
    /// On any numerical/queue error retain the previous scheduler state.
    pub fn advance_to(&mut self, at: u64) -> Result<Vec<Event>, Error> {
        let mut next = self.clone();
        let events = next.advance_inner(at)?;
        *self = next;
        Ok(events)
    }

    /// Couple one scheduler boundary to the actual simulated drive. The
    /// previous load/rate apply up to that boundary; an independent inhibit
    /// wins over a coincident STEP. No plant state is extrapolated on contact.
    pub fn advance_drive(
        &mut self,
        drive: &mut Drive,
        model: &Mechanics,
        motor: &Motor,
        at: u64,
        limits: Limits,
    ) -> Result<(drive::Report, Vec<Event>), Error> {
        if drive.time_ns() != self.now_ns
            || at < self.now_ns
            || self.next_event_ns()?.is_some_and(|t| t < at)
        {
            return Err(Error::TimeRegression);
        }
        let mut next = self.clone();
        let mut plant = *drive;
        if self.gate.demand.is_none() {
            plant.authorize(false, 0)?;
        }
        let mut report = if self.inhibit_due(at)? {
            plant.advance_to_inhibit(model, motor, at, self.loads, limits)?
        } else {
            plant.advance_to(model, motor, at, self.loads, limits)?
        };
        if report.termination.is_some() {
            next.now_ns = report.time_ns;
            next.closed_tick = true;
            let mut events = Vec::new();
            next.latch(Fault::Contact, &mut events);
            *drive = plant;
            *self = next;
            return Ok((report, events));
        }
        let mut events = next.advance_inner(at)?;
        if next.loads.axle_force_n != self.loads.axle_force_n
            || next.loads.body_moment_nm != self.loads.body_moment_nm
        {
            let disturbed = plant.advance_to(model, motor, at, next.loads, limits)?;
            if disturbed.termination.is_some() {
                report.sample = disturbed.sample;
                report.termination = disturbed.termination;
                for event in &mut events {
                    if matches!(event.kind, Kind::Applied { .. }) {
                        event.kind = Kind::Suppressed;
                    }
                }
                next.latch(Fault::Contact, &mut events);
                *drive = plant;
                *self = next;
                return Ok((report, events));
            }
        }
        match next.gate.demand {
            Some(rate) => {
                plant.authorize(true, rate)?;
            }
            None => {
                plant.authorize(false, 0)?;
            }
        }
        // Observe right-continuous inputs without consuming another STEP.
        let right = plant.advance_to(model, motor, at, next.loads, limits)?;
        report.sample = right.sample;
        report.termination = right.termination;
        if right.termination.is_some() {
            next.latch(Fault::Contact, &mut events);
        }
        *drive = plant;
        *self = next;
        Ok((report, events))
    }
}
