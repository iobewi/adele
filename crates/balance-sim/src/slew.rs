//! Causal signed STEP rate limiter on the integer-nanosecond timeline.
//!
//! Rate uses 10^-15 steps/s units, acceleration 10^-6 steps/s² units.
//! Phase is integrated with integer trapezoids. Target and zero knots
//! are split at the last full tick and, if necessary, one clipped tick.
use crate::clock::{Error, StepEdge};

const RATE_SCALE: i128 = 1_000_000_000_000_000;
const PHASE_SCALE: i128 = 2 * RATE_SCALE * 1_000_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlewClock {
    time_ns: u64,
    rate: i128,
    target: i128,
    acceleration: i128,
    limit: i32,
    remainder: i128,
    count: i64,
}

impl SlewClock {
    /// Acceleration is rounded down to a microstep/s² quantum so the
    /// configured bound is never intentionally exceeded.
    pub fn new(time_ns: u64, max_steps_s: i32, acceleration_steps_s2: f64) -> Result<Self, Error> {
        if !(1..=15_000).contains(&max_steps_s) || !(1e-6..=1e9).contains(&acceleration_steps_s2) {
            return Err(Error::InvalidRate);
        }
        Ok(Self {
            time_ns,
            rate: 0,
            target: 0,
            acceleration: (acceleration_steps_s2 * 1e6).floor() as i128,
            limit: max_steps_s,
            remainder: 0,
            count: 0,
        })
    }

    pub const fn time_ns(&self) -> u64 {
        self.time_ns
    }

    pub const fn count(&self) -> i64 {
        self.count
    }

    pub fn rate_steps_s(&self) -> f64 {
        self.rate as f64 / RATE_SCALE as f64
    }

    /// Returns whether rate clipping was needed. Does not jump the rate.
    pub fn authorize(&mut self, requested: i32) -> bool {
        let target = requested.clamp(-self.limit, self.limit);
        self.target = i128::from(target) * RATE_SCALE;
        target != requested
    }

    /// Immediate inhibit, not a deceleration request. Retains executed count.
    pub fn disable(&mut self) {
        self.rate = 0;
        self.target = 0;
        self.remainder = 0;
    }

    fn knot(&self) -> i128 {
        if self.rate.signum() == -self.target.signum() && self.rate != 0 {
            0
        } else {
            self.target
        }
    }

    fn knot_ticks(&self) -> Option<u64> {
        let distance = (self.knot() - self.rate).abs();
        if distance == 0 {
            None
        } else {
            Some((distance / self.acceleration).max(1) as u64)
        }
    }

    fn rate_after(&self, ticks: u64) -> i128 {
        let knot = self.knot();
        let delta = knot - self.rate;
        self.rate + delta.signum() * delta.abs().min(self.acceleration * i128::from(ticks))
    }

    fn area(&self, ticks: u64) -> i128 {
        (self.rate + self.rate_after(ticks)).saturating_mul(i128::from(ticks))
    }

    /// First ramp knot or STEP edge. Segments never span a rate reversal.
    pub fn next_boundary_ns(&self) -> Result<Option<u64>, Error> {
        let knot_ticks = self.knot_ticks();
        let direction = if self.rate == 0 {
            self.target.signum()
        } else {
            self.rate.signum()
        };
        if direction == 0 {
            return Ok(None);
        }
        let needed = PHASE_SCALE - direction * self.remainder;
        let ticks = if let Some(knot) = knot_ticks {
            if self.area(knot).saturating_mul(direction) < needed {
                knot
            } else {
                let (mut lo, mut hi) = (0, knot);
                while hi - lo > 1 {
                    let mid = lo + (hi - lo) / 2;
                    if self.area(mid).saturating_mul(direction) >= needed {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                hi
            }
        } else {
            let per_tick = 2 * self.rate.abs();
            ((needed + per_tick - 1) / per_tick) as u64
        };
        Ok(Some(
            self.time_ns.checked_add(ticks).ok_or(Error::Overflow)?,
        ))
    }

    /// Rate at the end of a proposed segment, without consuming phase.
    pub fn segment_end_rate(&self, time_ns: u64) -> Result<f64, Error> {
        let ticks = time_ns
            .checked_sub(self.time_ns)
            .ok_or(Error::TimeRegression)?;
        if self
            .next_boundary_ns()?
            .is_some_and(|boundary| time_ns > boundary)
        {
            return Err(Error::SkippedEdge);
        }
        Ok(self.rate_after(ticks) as f64 / RATE_SCALE as f64)
    }

    /// Discard a coincident STEP without counting it, on an independent inhibit.
    pub(crate) fn inhibit_at(&mut self, time_ns: u64) -> Result<(), Error> {
        self.segment_end_rate(time_ns)?;
        self.time_ns = time_ns;
        self.disable();
        Ok(())
    }

    /// Advance to a ramp knot, STEP edge, or earlier timestamp. Refuses to
    /// skip either event. Rejected advances are transactional.
    pub fn advance_to(&mut self, time_ns: u64) -> Result<Option<StepEdge>, Error> {
        self.segment_end_rate(time_ns)?;
        let ticks = time_ns - self.time_ns;
        let mut remainder = self
            .remainder
            .checked_add(self.area(ticks))
            .ok_or(Error::Overflow)?;
        let mut count = self.count;
        let event = if remainder.abs() >= PHASE_SCALE {
            let direction = remainder.signum() as i8;
            count = count
                .checked_add(i64::from(direction))
                .ok_or(Error::Overflow)?;
            remainder -= i128::from(direction) * PHASE_SCALE;
            Some(StepEdge {
                time_ns,
                direction,
                count,
            })
        } else {
            None
        };
        if remainder.abs() >= PHASE_SCALE {
            return Err(Error::Overflow);
        }
        self.rate = self.rate_after(ticks);
        self.remainder = remainder;
        self.count = count;
        self.time_ns = time_ns;
        Ok(event)
    }
}
