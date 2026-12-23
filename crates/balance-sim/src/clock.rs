//! Integer-nanosecond scheduling primitives, without controller access.
//!
//! A pulse clock accepts an already authorized constant signed rate. Its
//! fractional signed phase survives hold/reversal; disable clears only the
//! unexecuted fractional phase, never the executed count.
const SECOND: i128 = 1_000_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidRate,
    TimeRegression,
    Overflow,
    SkippedEdge,
    InvalidPhase,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "clock error: {self:?}")
    }
}

impl std::error::Error for Error {}

/// Absolute rational periodic deadline floor(origin + n*1e9/frequency).
pub fn periodic_deadline_ns(origin: u64, index: u64, hz: u32) -> Result<u64, Error> {
    if hz == 0 || hz > 1_000_000_000 {
        return Err(Error::InvalidRate);
    }
    let offset = u128::from(index) * SECOND as u128 / u128::from(hz);
    let offset = u64::try_from(offset).map_err(|_| Error::Overflow)?;
    origin.checked_add(offset).ok_or(Error::Overflow)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StepEdge {
    pub time_ns: u64,
    pub direction: i8,
    pub count: i64,
}

/// Exact integer accumulator for piecewise-constant normalized STEP rates.
/// Apply events at a timestamp before authorizing a new rate at that time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PulseClock {
    time_ns: u64,
    rate: i32,
    limit: i32,
    remainder: i128,
    count: i64,
}

impl PulseClock {
    pub fn new(time_ns: u64, max_steps_s: i32) -> Result<Self, Error> {
        if !(1..=1_000_000_000).contains(&max_steps_s) {
            return Err(Error::InvalidRate);
        }
        Ok(Self {
            time_ns,
            rate: 0,
            limit: max_steps_s,
            remainder: 0,
            count: 0,
        })
    }

    pub const fn count(&self) -> i64 {
        self.count
    }

    pub const fn rate(&self) -> i32 {
        self.rate
    }

    pub const fn time_ns(&self) -> u64 {
        self.time_ns
    }

    /// Set the already-authorized rate at the current absolute timestamp.
    /// Returns whether frequency clipping was needed. No retroactive edges.
    pub fn authorize(&mut self, requested: i32) -> bool {
        self.rate = requested.clamp(-self.limit, self.limit);
        self.rate != requested
    }

    pub fn disable(&mut self) {
        self.rate = 0;
        self.remainder = 0;
    }

    /// First integer tick reaching the next signed integer phase boundary.
    pub fn next_edge_ns(&self) -> Result<Option<u64>, Error> {
        if self.rate == 0 {
            return Ok(None);
        }
        let sign = i128::from(self.rate.signum());
        let remaining = SECOND - self.remainder * sign;
        let rate = i128::from(self.rate.unsigned_abs());
        let ticks = (remaining + rate - 1) / rate;
        let ticks = u64::try_from(ticks).map_err(|_| Error::Overflow)?;
        Ok(Some(
            self.time_ns.checked_add(ticks).ok_or(Error::Overflow)?,
        ))
    }

    /// Consume time up to an inhibit event, discarding a coincident STEP
    /// before it is counted. No earlier edge may be skipped.
    pub(crate) fn inhibit_at(&mut self, time_ns: u64) -> Result<(), Error> {
        if time_ns < self.time_ns {
            return Err(Error::TimeRegression);
        }
        if self.next_edge_ns()?.is_some_and(|edge| time_ns > edge) {
            return Err(Error::SkippedEdge);
        }
        self.time_ns = time_ns;
        self.disable();
        Ok(())
    }

    /// Move to or before the next edge. Never silently skip an edge.
    /// Rejected advances are transactional.
    pub fn advance_to(&mut self, time_ns: u64) -> Result<Option<StepEdge>, Error> {
        let duration = time_ns
            .checked_sub(self.time_ns)
            .ok_or(Error::TimeRegression)?;
        let edge = self.next_edge_ns()?;
        if edge.is_some_and(|next| time_ns > next) {
            return Err(Error::SkippedEdge);
        }
        let mut remainder = self.remainder + i128::from(duration) * i128::from(self.rate);
        let mut count = self.count;
        let event = if edge == Some(time_ns) {
            let direction = self.rate.signum() as i8;
            count = count
                .checked_add(i64::from(direction))
                .ok_or(Error::Overflow)?;
            remainder -= i128::from(direction) * SECOND;
            Some(StepEdge {
                time_ns,
                direction,
                count,
            })
        } else {
            None
        };
        if remainder.abs() >= SECOND {
            return Err(Error::Overflow);
        }
        self.remainder = remainder;
        self.count = count;
        self.time_ns = time_ns;
        Ok(event)
    }
}

/// Latched time-dependent phase classifications. Only explicitly observed,
/// event-bracketed phase states may update this tracker. It is not hardware
/// stall telemetry and never alters mechanical or command phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Synchronism {
    time_ns: u64,
    warning_since_ns: Option<u64>,
    well: i64,
    positive_crossings: u64,
    negative_crossings: u64,
    slipped: bool,
    persistent_loss: bool,
}

impl Synchronism {
    /// Explicit synchronized initialization. The caller must establish the
    /// mechanical reference; this does not change any motor or rotor state.
    pub const fn synchronized(time_ns: u64) -> Self {
        Self {
            time_ns,
            warning_since_ns: None,
            well: 0,
            positive_crossings: 0,
            negative_crossings: 0,
            slipped: false,
            persistent_loss: false,
        }
    }

    pub const fn crossings(&self) -> [u64; 2] {
        [self.positive_crossings, self.negative_crossings]
    }

    pub const fn slipped(&self) -> bool {
        self.slipped
    }

    pub const fn persistent_loss(&self) -> bool {
        self.persistent_loss
    }

    pub const fn latched_loss(&self) -> bool {
        self.slipped || self.persistent_loss
    }

    /// Next persistence deadline, even when no command or sample arrives.
    pub fn warning_deadline_ns(&self) -> Result<Option<u64>, Error> {
        if self.persistent_loss {
            return Ok(None);
        }
        self.warning_since_ns
            .map(|t| t.checked_add(10_000_000).ok_or(Error::Overflow))
            .transpose()
    }

    /// Apply a phase observation at a chronological event. Before applying
    /// an equal-time clear, latch any continuous warning lasting >=10 ms.
    pub fn observe(&mut self, time_ns: u64, phase: crate::motor::PhaseStatus) -> Result<(), Error> {
        if time_ns < self.time_ns {
            return Err(Error::TimeRegression);
        }
        if !phase.error_electrical_rad.is_finite()
            || !phase.well.is_finite()
            || phase.well.fract() != 0.0
            || phase.well.abs() >= (1_u64 << 53) as f64
        {
            return Err(Error::InvalidPhase);
        }
        let mut next = *self;
        if self
            .warning_deadline_ns()?
            .is_some_and(|deadline| time_ns >= deadline)
        {
            next.persistent_loss = true;
        }
        let well = phase.well as i64;
        let difference = well - self.well;
        if difference > 0 {
            next.positive_crossings = self
                .positive_crossings
                .checked_add(difference.unsigned_abs())
                .ok_or(Error::Overflow)?;
        } else if difference < 0 {
            next.negative_crossings = self
                .negative_crossings
                .checked_add(difference.unsigned_abs())
                .ok_or(Error::Overflow)?;
        }
        next.slipped |= difference != 0;
        next.well = well;
        next.warning_since_ns = if phase.warning {
            self.warning_since_ns.or(Some(time_ns))
        } else {
            None
        };
        next.time_ns = time_ns;
        *self = next;
        Ok(())
    }
}
