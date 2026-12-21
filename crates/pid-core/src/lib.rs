#![no_std]
#![forbid(unsafe_code)]
#![doc = include_str!("../README.md")]

//! Integer feedback-control mathematics, independent of sensors and actuators.
//!
//! Stateless P/PD and a stateful P/PI/PD/PID controller with transactional gain changes.
//! The caller owns units, timekeeping, feedback polarity and actuator limits.

mod stateful;

pub use stateful::{
    Derivative, Gains, Limits, Pid, PidConfig, PidError, Sample, Snapshot, Transition,
    TransitionOutcome, TransitionPolicy,
};

/// Rational gain. Valid gains have a non-negative numerator and positive denominator.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Gain {
    pub numerator: i32,
    pub denominator: i32,
}

impl Gain {
    pub const fn new(numerator: i32, denominator: i32) -> Self {
        Self {
            numerator,
            denominator,
        }
    }

    pub const fn is_valid(self) -> bool {
        self.numerator >= 0 && self.denominator > 0
    }

    fn apply(self, value: i32) -> i64 {
        // The product of two i32 values fits in i64. Pd validates the divisor.
        i64::from(self.numerator) * i64::from(value) / i64::from(self.denominator)
    }
}

/// Errors from controller configuration or arithmetic.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error {
    InvalidGain,
    OutputOverflow,
}

/// Stateless proportional-derivative evaluator with validated, immutable gains.
///
/// Set the derivative gain to zero for proportional-only evaluation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Pd {
    kp: Gain,
    kd: Gain,
}

impl Pd {
    pub fn new(kp: Gain, kd: Gain) -> Result<Self, Error> {
        if !kp.is_valid() || !kd.is_valid() {
            return Err(Error::InvalidGain);
        }
        Ok(Self { kp, kd })
    }

    /// Return the unsaturated sum of the P and D terms.
    ///
    /// The caller supplies signed deviation and its derivative in compatible units.
    /// Each rational term is truncated toward zero before summation. No feedback
    /// polarity, discretization, timekeeping or output saturation is applied here.
    pub fn evaluate(self, deviation: i32, deviation_rate: i32) -> Result<i64, Error> {
        let p = self.kp.apply(deviation);
        let d = self.kd.apply(deviation_rate);
        p.checked_add(d).ok_or(Error::OutputOverflow)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_gains_in_either_term() {
        let valid = Gain::new(1, 1);
        for invalid in [Gain::new(-1, 1), Gain::new(1, 0), Gain::new(1, -1)] {
            assert_eq!(Pd::new(invalid, valid), Err(Error::InvalidGain));
            assert_eq!(Pd::new(valid, invalid), Err(Error::InvalidGain));
        }
    }

    #[test]
    fn proportional_only() {
        let pd = Pd::new(Gain::new(3, 2), Gain::new(0, 1)).unwrap();
        assert_eq!(pd.evaluate(4, i32::MAX), Ok(6));
        assert_eq!(pd.evaluate(-4, i32::MIN), Ok(-6));
    }

    #[test]
    fn combines_independent_terms() {
        let pd = Pd::new(Gain::new(2, 1), Gain::new(3, 1)).unwrap();
        assert_eq!(pd.evaluate(3, 2), Ok(12));
        assert_eq!(pd.evaluate(3, -2), Ok(0));
        assert_eq!(pd.evaluate(-3, -2), Ok(-12));
    }

    #[test]
    fn truncates_each_term_toward_zero() {
        let pd = Pd::new(Gain::new(1, 2), Gain::new(1, 2)).unwrap();
        assert_eq!(pd.evaluate(1, 1), Ok(0));
        assert_eq!(pd.evaluate(-1, -1), Ok(0));
        assert_eq!(pd.evaluate(-3, -3), Ok(-2));
        assert_eq!(pd.evaluate(3, 3), Ok(2));
    }

    #[test]
    fn matches_wide_integer_oracle_at_boundaries() {
        let gains = [
            Gain::new(0, 1),
            Gain::new(1, 1),
            Gain::new(3, 7),
            Gain::new(i32::MAX, 1),
            Gain::new(i32::MAX, i32::MAX),
        ];
        let inputs = [i32::MIN, -1001, -1, 0, 1, 1001, i32::MAX];
        for kp in gains {
            for kd in gains {
                let pd = Pd::new(kp, kd).unwrap();
                for deviation in inputs {
                    for rate in inputs {
                        let p = i128::from(kp.numerator) * i128::from(deviation)
                            / i128::from(kp.denominator);
                        let d = i128::from(kd.numerator) * i128::from(rate)
                            / i128::from(kd.denominator);
                        let expected = i64::try_from(p + d).unwrap();
                        assert_eq!(pd.evaluate(deviation, rate), Ok(expected));
                    }
                }
            }
        }
    }
}
