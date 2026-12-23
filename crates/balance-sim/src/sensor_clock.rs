//! Independent stochastic calendar. Physical knots refine the analog input;
//! only the rational noise clock advances the stochastic streams.
use crate::clock::{self, periodic_deadline_ns};
use crate::sensor::{self, Config, Ideal, Interpolation, Observation, Sensor};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Clock(clock::Error),
    Sensor(sensor::Error),
    SkippedNoiseTick,
}

impl From<clock::Error> for Error {
    fn from(error: clock::Error) -> Self {
        Self::Clock(error)
    }
}

impl From<sensor::Error> for Error {
    fn from(error: sensor::Error) -> Self {
        Self::Sensor(error)
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "sensor clock error: {self:?}")
    }
}

impl std::error::Error for Error {}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClockedSensor {
    sensor: Sensor,
    origin_ns: u64,
    last_noise_ns: u64,
    next_index: u64,
    noise_hz: u32,
}

impl ClockedSensor {
    pub fn new(config: Config, start_ns: u64, noise_hz: u32, ideal: Ideal) -> Result<Self, Error> {
        periodic_deadline_ns(start_ns, 1, noise_hz)?;
        Ok(Self {
            sensor: Sensor::new(config, start_ns, ideal)?,
            origin_ns: start_ns,
            last_noise_ns: start_ns,
            next_index: 1,
            noise_hz,
        })
    }

    pub fn next_noise_ns(&self) -> Result<u64, Error> {
        Ok(periodic_deadline_ns(
            self.origin_ns,
            self.next_index,
            self.noise_hz,
        )?)
    }

    pub const fn time_ns(&self) -> u64 {
        self.sensor.time_ns()
    }

    /// Advance at physical knots, splitting explicitly at every scheduled
    /// noise tick. Noise is held on the preceding interval, renewed on the
    /// right at the tick. Brownian increments use the noise-clock interval.
    pub fn advance_to(
        &mut self,
        at: u64,
        ideal: Ideal,
        interpolation: Interpolation,
    ) -> Result<(), Error> {
        let tick = self.next_noise_ns()?;
        if at > tick {
            return Err(Error::SkippedNoiseTick);
        }
        let mut next = *self;
        next.sensor.advance_held_random(at, ideal, interpolation)?;
        if at == tick {
            next.sensor.renew_random(at - next.last_noise_ns, ideal)?;
            next.last_noise_ns = at;
            next.next_index = next
                .next_index
                .checked_add(1)
                .ok_or(clock::Error::Overflow)?;
            next.next_noise_ns()?;
        }
        *self = next;
        Ok(())
    }

    pub fn replace_at_current_time(&mut self, ideal: Ideal) -> Result<(), Error> {
        Ok(self.sensor.replace_at_current_time(ideal)?)
    }

    pub fn acquire(&self) -> Result<Observation, Error> {
        Ok(self.sensor.acquire()?)
    }

    pub fn analog_si(&self) -> Ideal {
        self.sensor.analog_si()
    }
}
