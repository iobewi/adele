//! Production-controller boundary. No plant state or simulator clock hidden
//! in a sample. The external gate and the serial production clock are distinct.
use crate::sensor::{AxisReading, Observation};
use attitude_estimator::{
    AccelerationAid, AngularVelocity, Calibration, EstimatorConfig, EstimatorState,
    EstimatorUpdate, Immobility, ImmobilizationAssertion, InertialSample, Measurement, Mounting,
    SampleTime, SpecificForce, GYRO_ONLY_LIMIT_US,
};
use balance_control::{
    ArmAuthorization, Config, EstimatePolicy, EstimatedBalanceController, EstimatedCycle,
    EstimatedFault, Gain, VelocityCommand,
};
use pid_core::Limits;
use std::collections::{BTreeMap, VecDeque};

fn triad<T>(
    axes: [AxisReading; 3],
    convert: impl FnOnce([i32; 3]) -> Result<T, attitude_estimator::RepresentationError>,
) -> Measurement<T> {
    if axes.iter().any(|a| a.physical.is_none()) {
        return Measurement::Invalid;
    }
    if axes.iter().any(|a| a.saturated) {
        return Measurement::Saturated;
    }
    match convert(axes.map(|a| a.physical.unwrap_or_default())) {
        Ok(v) => Measurement::Available(v),
        Err(_) => Measurement::Invalid,
    }
}

/// Convert acquisition time by floor; never substitute delivery time or
/// inject a true acceleration hint. Sensor mounting is caller calibration.
pub fn inertial_sample(observation: Observation) -> InertialSample {
    InertialSample {
        sample_time: SampleTime::from_us(observation.acquisition_ns / 1000),
        specific_force: triad(observation.accel_ug, SpecificForce::from_ug),
        angular_velocity: triad(observation.gyro_mdeg_s, AngularVelocity::from_mdeg_s),
        acceleration_aid: AccelerationAid::Absent,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Latency {
    pub delivery_ns: u64,
    pub projection_ns: u64,
    pub completion_ns: u64,
    pub transport_ns: u64,
}

impl Default for Latency {
    fn default() -> Self {
        Self {
            delivery_ns: 350_000,
            projection_ns: 80_000,
            completion_ns: 109_000,
            transport_ns: 541_000,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Production(EstimatedFault),
    Watchdog,
    ExternalInhibit,
    Time,
    Overflow,
    Busy,
    InvalidLatency,
    QueueBudget,
}

impl std::fmt::Display for Fault {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "control adapter fault: {self:?}")
    }
}
impl std::error::Error for Fault {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Acquired(u64),
    Missing(u64),
    Delivered(u64),
    Entry(u64),
    Completed(Result<EstimatedCycle, EstimatedFault>),
    Suppressed(u64),
    Applied(VelocityCommand),
    Inhibited(Fault),
}

#[derive(Clone, Copy)]
struct Ticket {
    observation: Observation,
    latency: Latency,
}

struct Pending {
    finish_ns: u64,
    acquisition_ns: u64,
    result: Result<EstimatedCycle, EstimatedFault>,
    transport_ns: u64,
    gyro_origin_us: Option<u64>,
}

/// Common-mode STEP counter capture from an actual dynamic drive edge
/// accumulator. F1 has no applied field STEP counter.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CommittedSteps {
    pub sample_time_us: u64,
    pub emitted_steps: i64,
    pub radius_um: u64,
    pub track_width_um: u64,
    pub steps_per_revolution: u64,
    pub max_steps_per_s: u64,
}

/// Read-only observation taken from the production boundary. No plant state.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CommittedObservation {
    pub time_ns: u64,
    pub attitude: attitude_estimator::AttitudeSnapshot,
    pub acquisition: Option<InertialSample>,
    pub wheels: Option<CommittedSteps>,
    pub armed: bool,
    pub fault: Option<Fault>,
    pub ended: bool,
}

pub type Observer = Box<dyn FnMut(CommittedObservation) + Send>;

struct ObservationCache {
    state: CommittedObservation,
    callback: Observer,
}

const QUEUE_LIMIT: usize = 4096;

pub struct Adapter {
    controller: EstimatedBalanceController,
    now_ns: u64,
    max_age_us: u64,
    anchor_us: Option<u64>,
    gyro_origin_us: Option<u64>,
    fault: Option<Fault>,
    demand: Option<VelocityCommand>,
    delivery: BTreeMap<(u64, u64), Ticket>,
    waiting: VecDeque<Ticket>,
    pending: Option<Pending>,
    transport: BTreeMap<(u64, u64), VelocityCommand>,
    last_applied: Option<u64>,
    last_acquisition: Option<u64>,
    observer: Option<ObservationCache>,
    navigation_reference_mdeg: i32,
}

fn add(a: u64, b: u64) -> Result<u64, Fault> {
    a.checked_add(b).ok_or(Fault::Overflow)
}

impl Adapter {
    /// Production PD by default, explicit production PID opt-in.
    pub fn new(
        at: u64,
        config: Config,
        estimator: EstimatorConfig,
        calibration: Calibration,
        mounting: Mounting,
        policy: EstimatePolicy,
        pid: Option<(Gain, Limits)>,
    ) -> Result<Self, Fault> {
        let controller = match pid {
            Some((ki, limits)) => EstimatedBalanceController::new_with_pid(
                config,
                estimator,
                calibration,
                mounting,
                policy,
                ki,
                limits,
            ),
            None => {
                EstimatedBalanceController::new(config, estimator, calibration, mounting, policy)
            }
        }
        .map_err(Fault::Production)?;
        Ok(Self {
            controller,
            now_ns: at,
            max_age_us: config.max_sample_age_us,
            anchor_us: None,
            gyro_origin_us: None,
            fault: None,
            demand: None,
            delivery: BTreeMap::new(),
            waiting: VecDeque::new(),
            pending: None,
            transport: BTreeMap::new(),
            last_applied: None,
            last_acquisition: None,
            observer: None,
            navigation_reference_mdeg: 0,
        })
    }

    pub const fn time_ns(&self) -> u64 {
        self.now_ns
    }
    pub const fn fault(&self) -> Option<Fault> {
        self.fault
    }
    /// Only returned after completion and transport; None is inhibited.
    pub const fn demand(&self) -> Option<VelocityCommand> {
        self.demand
    }

    /// Opt-in host observation. Install before initialization, at an idle
    /// boundary. The callback must not feed state back into the simulator.
    pub fn observe(&mut self, callback: Observer) -> Result<(), Fault> {
        self.idle()?;
        self.observer = Some(ObservationCache {
            state: CommittedObservation {
                time_ns: self.now_ns,
                attitude: self.controller.snapshot(),
                acquisition: None,
                wheels: None,
                armed: self.controller.is_armed(),
                fault: self.fault,
                ended: false,
            },
            callback,
        });
        self.publish_observation(false);
        Ok(())
    }

    /// The last committed projection remains available during virtual busy
    /// periods and is not advanced by a suppressed callback.
    pub fn committed_observation(&self) -> Option<CommittedObservation> {
        self.observer.as_ref().map(|cache| cache.state)
    }

    fn commit_observation(&mut self) {
        if let Some(cache) = &mut self.observer {
            cache.state.attitude = self.controller.snapshot();
            cache.state.armed = self.controller.is_armed();
        }
    }

    /// Only changes the optional observation cache; never a control input.
    pub(crate) fn capture_steps(&mut self, wheels: CommittedSteps) {
        if let Some(cache) = &mut self.observer {
            cache.state.wheels = Some(wheels);
        }
    }

    fn observe_acquisition(&mut self, observation: Observation) {
        if let Some(cache) = &mut self.observer {
            cache.state.acquisition = Some(inertial_sample(observation));
        }
    }

    pub(crate) fn publish_observation(&mut self, ended: bool) {
        if let Some(cache) = &mut self.observer {
            cache.state.time_ns = self.now_ns;
            cache.state.fault = self.fault;
            if self.fault.is_some() {
                cache.state.armed = false;
            }
            cache.state.ended = ended;
            (cache.callback)(cache.state);
        }
    }

    fn idle(&self) -> Result<(), Fault> {
        if let Some(fault) = self.fault {
            return Err(fault);
        }
        if self.pending.is_some() || !self.delivery.is_empty() || !self.waiting.is_empty() {
            return Err(Fault::Busy);
        }
        Ok(())
    }

    /// The caller explicitly asserts synthetic immobilization, never inferred
    /// from a plant truth array by the adapter.
    pub fn begin_initialization(
        &mut self,
        assertion: ImmobilizationAssertion,
    ) -> Result<bool, Fault> {
        self.idle()?;
        let result = self.controller.begin_initialization(assertion);
        self.commit_observation();
        self.publish_observation(false);
        Ok(result)
    }

    pub fn initialize_sample(
        &mut self,
        observation: Observation,
        assertion: Immobility,
    ) -> Result<EstimatorUpdate, Fault> {
        self.idle()?;
        if observation.acquisition_ns > self.now_ns {
            return Err(Fault::Time);
        }
        let result = self.controller.initialize_sample(
            &inertial_sample(observation),
            assertion,
            self.now_ns / 1000,
        );
        self.observe_acquisition(observation);
        self.commit_observation();
        if let Err(fault) = result {
            self.latch(Fault::Production(fault), &mut Vec::new());
        }
        self.publish_observation(false);
        result.map_err(Fault::Production)
    }

    pub fn arm(&mut self, authorization: ArmAuthorization) -> Result<(), Fault> {
        self.idle()?;
        let already = self.controller.is_armed();
        if let Err(error) = self.controller.arm(self.now_ns / 1000, authorization) {
            if self.controller.fault().is_some() {
                self.commit_observation();
                self.latch(Fault::Production(error), &mut Vec::new());
            }
            return Err(Fault::Production(error));
        }
        if !already {
            self.anchor_us = self
                .controller
                .control_estimate()
                .sample_time
                .map(|t| t.us());
        }
        self.commit_observation();
        self.publish_observation(false);
        Ok(())
    }

    /// Snapshot is withheld during a synchronous call's simulated busy period.
    pub fn snapshot(&self) -> Option<attitude_estimator::AttitudeSnapshot> {
        self.pending.is_none().then(|| self.controller.snapshot())
    }

    /// Read-only production PID diagnostics, only after the actual callback completes.
    pub fn pid_snapshot(&self) -> Option<&pid_core::Snapshot> {
        if self.pending.is_some() {
            None
        } else {
            self.controller.pid_snapshot()
        }
    }

    pub fn watchdog_deadline_ns(&self) -> Result<Option<u64>, Fault> {
        if self.fault.is_some() {
            return Ok(None);
        }
        // A successful calculation does not renew the command held by the plant.
        let age = self
            .anchor_us
            .into_iter()
            .chain(
                self.last_applied
                    .filter(|_| self.demand.is_some())
                    .map(|t| t / 1000),
            )
            .min()
            .map(|t| {
                add(add(t, self.max_age_us)?, 1)?
                    .checked_mul(1000)
                    .ok_or(Fault::Overflow)
            })
            .transpose()?;
        let gyro = self
            .gyro_origin_us
            .map(|t| {
                add(t, GYRO_ONLY_LIMIT_US)?
                    .checked_mul(1000)
                    .ok_or(Fault::Overflow)
            })
            .transpose()?;
        Ok(age.into_iter().chain(gyro).min())
    }

    pub fn next_event_ns(&self) -> Result<Option<u64>, Fault> {
        Ok(self
            .watchdog_deadline_ns()?
            .into_iter()
            .chain(self.delivery.first_key_value().map(|(key, _)| key.0))
            .chain(self.pending.as_ref().map(|p| p.finish_ns))
            .chain(self.transport.first_key_value().map(|(key, _)| key.0))
            .min())
    }

    /// Queue the actual acquisition at the current time. Missing samples
    /// are explicit and cannot renew demand. Latency may vary by acquisition.
    pub fn acquire(
        &mut self,
        observation: Observation,
        latency: Latency,
        missing: bool,
    ) -> Result<Option<Event>, Fault> {
        if observation.acquisition_ns != self.now_ns
            || self.last_acquisition.is_some_and(|t| t >= self.now_ns)
        {
            return Err(Fault::Time);
        }
        if latency.projection_ns > latency.completion_ns {
            return Err(Fault::InvalidLatency);
        }
        if self.delivery.len() + self.waiting.len() >= QUEUE_LIMIT {
            return Err(Fault::QueueBudget);
        }
        let due = add(self.now_ns, latency.delivery_ns)?;
        add(add(due, latency.completion_ns)?, latency.transport_ns)?;
        self.last_acquisition = Some(self.now_ns);
        if missing {
            return Ok(Some(Event::Missing(self.now_ns)));
        }
        if self.fault.is_some() {
            return Ok(Some(Event::Suppressed(self.now_ns)));
        }
        self.delivery.insert(
            (due, self.now_ns),
            Ticket {
                observation,
                latency,
            },
        );
        Ok(None)
    }

    fn latch(&mut self, fault: Fault, events: &mut Vec<Event>) {
        // Even a repeated inhibit must leave no authorized command.
        self.demand = None;
        self.transport.clear();
        if self.fault.is_none() {
            self.fault = Some(fault);
            events.push(Event::Inhibited(fault));
            for ticket in self.waiting.drain(..) {
                events.push(Event::Suppressed(ticket.observation.acquisition_ns));
            }
            if self.pending.is_none() {
                let _ = self.controller.watchdog(self.now_ns / 1000);
                self.controller.disarm();
            }
            self.publish_observation(false);
        }
    }

    /// External physical termination/inhibit wins before equal-time events.
    pub fn inhibit(&mut self) -> Vec<Event> {
        let mut events = Vec::new();
        self.latch(Fault::ExternalInhibit, &mut events);
        events
    }

    /// Physically terminate at the next boundary (or an earlier physical
    /// event) before any equal-time callback or command can be published.
    pub fn inhibit_at(&mut self, at: u64) -> Result<Vec<Event>, Fault> {
        if at < self.now_ns || self.next_event_ns()?.is_some_and(|t| t < at) {
            return Err(Fault::Time);
        }
        self.now_ns = at;
        let mut events = self.inhibit();
        events.extend(self.advance_to(at)?);
        Ok(events)
    }

    /// Simulation-only reference, sampled at the next actual controller entry.
    pub(crate) fn navigation_reference(&mut self, reference_mdeg: i32) {
        self.navigation_reference_mdeg = reference_mdeg.clamp(-2_000, 2_000);
    }

    fn start(&mut self, events: &mut Vec<Event>) -> Result<(), Fault> {
        if self.pending.is_some() || self.fault.is_some() {
            return Ok(());
        }
        let Some(ticket) = self.waiting.front().copied() else {
            return Ok(());
        };
        let projection = add(self.now_ns, ticket.latency.projection_ns)?;
        let completion = add(self.now_ns, ticket.latency.completion_ns)?;
        add(completion, ticket.latency.transport_ns)?;
        self.waiting.pop_front();
        let stamps = [self.now_ns, projection, completion];
        let mut calls = 0_usize;
        events.push(Event::Entry(ticket.observation.acquisition_ns));
        let result = self.controller.update_with_reference(
            &inertial_sample(ticket.observation),
            || {
                let time = stamps[calls.min(2)] / 1000;
                calls += 1;
                time
            },
            self.navigation_reference_mdeg,
        );
        // Production may return early at entry/projection. No fake later read.
        let finish_ns = stamps[calls.saturating_sub(1).min(2)];
        let snapshot = self.controller.snapshot();
        let gyro_origin_us = if snapshot.state == EstimatorState::GyroOnly {
            snapshot.gyro_only_elapsed_us.and_then(|elapsed| {
                snapshot
                    .sample_time
                    .and_then(|t| t.us().checked_sub(elapsed))
            })
        } else {
            None
        };
        self.pending = Some(Pending {
            finish_ns,
            acquisition_ns: ticket.observation.acquisition_ns,
            result,
            transport_ns: ticket.latency.transport_ns,
            gyro_origin_us,
        });
        Ok(())
    }

    fn complete(&mut self, events: &mut Vec<Event>) -> Result<(), Fault> {
        let pending = self.pending.take().ok_or(Fault::Busy)?;
        // The real object has already read its finish clock. Only now may
        // the independent watchdog call it, even after an earlier inhibit.
        if self.fault.is_some() {
            let _ = self.controller.watchdog(self.now_ns / 1000);
            self.controller.disarm();
            events.push(Event::Suppressed(pending.acquisition_ns));
            return Ok(());
        }
        self.commit_observation();
        events.push(Event::Completed(pending.result));
        match pending.result {
            Err(fault) => self.latch(Fault::Production(fault), events),
            Ok(EstimatedCycle::Command(command)) => {
                self.anchor_us = Some(pending.acquisition_ns / 1000);
                self.gyro_origin_us = pending.gyro_origin_us;
                if self.transport.len() >= QUEUE_LIMIT {
                    self.latch(Fault::QueueBudget, events);
                } else {
                    self.transport.insert(
                        (
                            add(self.now_ns, pending.transport_ns)?,
                            pending.acquisition_ns,
                        ),
                        command,
                    );
                }
            }
            Ok(_) => {}
        }
        self.publish_observation(false);
        Ok(())
    }

    /// Move to the next event or an earlier physical boundary. A synchronous
    /// production call is not reentered during its virtual execution.
    pub fn advance_to(&mut self, at: u64) -> Result<Vec<Event>, Fault> {
        self.advance_boundary(at, None)
    }

    /// The physical scheduler calls this after advancing with previous
    /// inputs and applying any right-continuous disturbance. Acquisition
    /// precedes delivery at the same tick; watchdog expiry precedes both.
    pub fn advance_boundary(
        &mut self,
        at: u64,
        acquisition: Option<(Observation, Latency, bool)>,
    ) -> Result<Vec<Event>, Fault> {
        if at < self.now_ns || self.next_event_ns()?.is_some_and(|t| t < at) {
            return Err(Fault::Time);
        }
        if let Some((observation, latency, _)) = acquisition {
            if observation.acquisition_ns != at || self.last_acquisition.is_some_and(|t| t >= at) {
                return Err(Fault::Time);
            }
            if latency.projection_ns > latency.completion_ns {
                return Err(Fault::InvalidLatency);
            }
            if self.delivery.len() + self.waiting.len() >= QUEUE_LIMIT {
                return Err(Fault::QueueBudget);
            }
            add(
                add(add(at, latency.delivery_ns)?, latency.completion_ns)?,
                latency.transport_ns,
            )?;
        }
        self.now_ns = at;
        let mut events = Vec::new();
        if self.watchdog_deadline_ns()?.is_some_and(|t| t <= at) {
            self.latch(Fault::Watchdog, &mut events);
        }
        if let Some((observation, latency, missing)) = acquisition {
            events.push(Event::Acquired(at));
            if let Some(event) = self.acquire(observation, latency, missing)? {
                events.push(event);
            }
        }
        while self
            .delivery
            .first_key_value()
            .is_some_and(|(key, _)| key.0 == at)
        {
            let (_, ticket) = self.delivery.pop_first().expect("checked nonempty");
            self.observe_acquisition(ticket.observation);
            events.push(Event::Delivered(ticket.observation.acquisition_ns));
            if self.fault.is_some() {
                events.push(Event::Suppressed(ticket.observation.acquisition_ns));
            } else {
                self.waiting.push_back(ticket);
            }
        }
        loop {
            if self.pending.as_ref().is_some_and(|p| p.finish_ns == at) {
                self.complete(&mut events)?;
            }
            if let Err(fault) = self.start(&mut events) {
                self.latch(fault, &mut events);
            }
            if self.pending.as_ref().is_none_or(|p| p.finish_ns != at) {
                break;
            }
        }
        while self
            .transport
            .first_key_value()
            .is_some_and(|(key, _)| key.0 == at)
        {
            let ((_, acquisition_ns), command) =
                self.transport.pop_first().expect("checked transport");
            if self.fault.is_some() || self.last_applied.is_some_and(|t| t >= acquisition_ns) {
                events.push(Event::Suppressed(acquisition_ns));
            } else if at / 1000 - acquisition_ns / 1000 > self.max_age_us {
                // A continually renewed estimator anchor cannot authorize a
                // stale command from a much older acquisition.
                self.latch(Fault::Watchdog, &mut events);
            } else {
                self.last_applied = Some(acquisition_ns);
                self.demand = Some(command);
                events.push(Event::Applied(command));
            }
        }
        self.publish_observation(false);
        Ok(events)
    }

    /// Disarm without clearing the supervisory fault. No queued command
    /// survives disarm; the call must not reenter a virtual active callback.
    pub fn disarm(&mut self) -> Result<(), Fault> {
        self.navigation_reference_mdeg = 0;
        if self.pending.is_some() {
            return Err(Fault::Busy);
        }
        self.controller.disarm();
        self.demand = None;
        self.anchor_us = None;
        self.gyro_origin_us = None;
        self.transport.clear();
        self.last_applied = None;
        if self.fault.is_none() {
            self.commit_observation();
        }
        self.publish_observation(false);
        Ok(())
    }

    /// Explicit reset discards every pending result and clears the production
    /// lifecycle. Refuse reset while a synchronous call is still in flight.
    pub fn reset(&mut self) -> Result<(), Fault> {
        self.navigation_reference_mdeg = 0;
        if self.pending.is_some() {
            return Err(Fault::Busy);
        }
        self.controller.reset();
        self.fault = None;
        self.demand = None;
        self.anchor_us = None;
        self.gyro_origin_us = None;
        self.delivery.clear();
        self.waiting.clear();
        self.transport.clear();
        self.last_applied = None;
        self.last_acquisition = None;
        // A reset requires a new telemetry epoch and observer.
        self.observer = None;
        Ok(())
    }
}
