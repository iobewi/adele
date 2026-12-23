//! Sensor/event-side coordinator. Physical truth is confined to this side;
//! the production adapter receives only a quantized Observation.
use crate::acquisition::Schedule;
use crate::clock;
use crate::control_adapter::{Adapter, Event, Fault};
use crate::sensor::{Ideal, Interpolation, Observation};
use crate::sensor_clock::{self, ClockedSensor};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Clock(clock::Error),
    Sensor(sensor_clock::Error),
    Adapter(Fault),
    Time,
}

impl From<clock::Error> for Error {
    fn from(error: clock::Error) -> Self {
        Self::Clock(error)
    }
}
impl From<sensor_clock::Error> for Error {
    fn from(error: sensor_clock::Error) -> Self {
        Self::Sensor(error)
    }
}
impl From<Fault> for Error {
    fn from(error: Fault) -> Self {
        Self::Adapter(error)
    }
}
impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "observation pipeline error: {self:?}")
    }
}
impl std::error::Error for Error {}

/// Start from an explicitly initialized sensor and matching simulator time.
/// The production lifecycle is still performed via the adapter, not inferred
/// from physical truth. No plant integration or gain search here.
pub struct Pipeline {
    sensor: ClockedSensor,
    schedule: Schedule,
    next_index: u64,
}
impl Pipeline {
    pub fn new(sensor: ClockedSensor, schedule: Schedule, first_index: u64) -> Result<Self, Error> {
        if schedule.at(first_index)?.0 < sensor.time_ns() {
            return Err(Error::Time);
        }
        Ok(Self {
            sensor,
            schedule,
            next_index: first_index,
        })
    }

    /// Change right-limit truth after command application at the current time.
    /// Does not acquire another sample or advance the filter.
    pub fn replace_truth(&mut self, right: Ideal) -> Result<(), Error> {
        self.sensor.replace_at_current_time(right)?;
        Ok(())
    }

    /// Next independent stochastic, acquisition or control boundary.
    /// The physics driver may additionally insert smaller integration knots.
    pub fn next_event_ns(&self, adapter: &Adapter) -> Result<u64, Error> {
        if adapter.time_ns() != self.sensor.time_ns() {
            return Err(Error::Time);
        }
        Ok(self
            .sensor
            .next_noise_ns()?
            .min(self.schedule.at(self.next_index)?.0)
            .min(adapter.next_event_ns()?.unwrap_or(u64::MAX)))
    }

    /// Next acquisition, distinct from delivery and completion boundaries.
    pub fn next_acquisition_ns(&self) -> Result<u64, Error> {
        Ok(self.schedule.at(self.next_index)?.0)
    }

    /// Advance the continuous sensor from the previous knot to the left
    /// limit, then apply the right-continuous truth before acquisition.
    /// Missing is meaningful only on an acquisition boundary.
    pub fn advance_to(
        &mut self,
        adapter: &mut Adapter,
        at: u64,
        left: Ideal,
        right: Ideal,
        missing: bool,
    ) -> Result<(Option<Observation>, Vec<Event>), Error> {
        self.advance_with_delivery(adapter, at, left, right, missing, None)
    }

    /// One explicitly delayed acquisition; no change to physical sampling.
    pub fn advance_with_delivery(
        &mut self,
        adapter: &mut Adapter,
        at: u64,
        left: Ideal,
        right: Ideal,
        missing: bool,
        delivery_ns: Option<u64>,
    ) -> Result<(Option<Observation>, Vec<Event>), Error> {
        if at < self.sensor.time_ns() || at > self.next_event_ns(adapter)? {
            return Err(Error::Time);
        }
        let (due, mut latency) = self.schedule.at(self.next_index)?;
        if (missing || delivery_ns.is_some()) && at != due {
            return Err(Error::Time);
        }
        if let Some(delay) = delivery_ns {
            latency.delivery_ns = delay;
        }
        let mut next = self.sensor;
        if at > next.time_ns() {
            next.advance_to(at, left, Interpolation::Linear)?;
        }
        next.replace_at_current_time(right)?;
        let acquisition = if at == due {
            Some(next.acquire()?)
        } else {
            None
        };
        let index = if acquisition.is_some() {
            self.next_index
                .checked_add(1)
                .ok_or(clock::Error::Overflow)?
        } else {
            self.next_index
        };
        self.schedule.at(index)?;
        let events =
            adapter.advance_boundary(at, acquisition.map(|obs| (obs, latency, missing)))?;
        self.sensor = next;
        self.next_index = index;
        Ok((acquisition.filter(|_| !missing), events))
    }
}
