//! Stateful integer PID controller with transactional gain changes.

use crate::Gain;

const MICROS_PER_SECOND: i128 = 1_000_000;

/// The three rational gains. A zero numerator disables that term.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Gains {
    pub kp: Gain,
    pub ki: Gain,
    pub kd: Gain,
}

impl Gains {
    pub const fn is_valid(self) -> bool {
        self.kp.is_valid() && self.ki.is_valid() && self.kd.is_valid()
    }
}

/// Inclusive limits in the caller's output units.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Limits {
    pub min: i32,
    pub max: i32,
}

impl Limits {
    pub const fn new(min: i32, max: i32) -> Self {
        Self { min, max }
    }

    pub const fn is_valid(self) -> bool {
        self.min <= self.max
    }

    fn contains(self, other: Self) -> bool {
        other.is_valid() && self.min <= other.min && other.max <= self.max
    }

    fn clamp_wide(self, value: i128) -> i128 {
        value.clamp(i128::from(self.min), i128::from(self.max))
    }
}

/// Configuration of the stateful regulator. Only gains can change in a cycle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PidConfig {
    pub gains: Gains,
    pub output_limits: Limits,
    pub integral_limits: Limits,
    pub min_dt_us: u32,
    pub max_dt_us: u32,
}

impl PidConfig {
    pub fn validate(self) -> Result<(), PidError> {
        if !self.gains.is_valid() {
            return Err(PidError::InvalidGain);
        }
        if !self.output_limits.is_valid() {
            return Err(PidError::InvalidOutputLimits);
        }
        if !self.integral_limits.is_valid()
            || self.integral_limits.min > 0
            || self.integral_limits.max < 0
        {
            return Err(PidError::InvalidIntegralLimits);
        }
        if self.min_dt_us == 0 || self.min_dt_us > self.max_dt_us {
            return Err(PidError::InvalidIntervalLimits);
        }
        Ok(())
    }
}

/// Invalid public configuration or cycle input. Errors leave state unchanged.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PidError {
    InvalidGain,
    InvalidOutputLimits,
    InvalidIntegralLimits,
    InvalidIntervalLimits,
    InvalidInterval,
    InvalidEffectiveLimits,
}

/// Select the derivative source explicitly for each accepted sample.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Derivative {
    /// Signed error rate in error units per second.
    External(i32),
    /// Difference of consecutive accepted errors divided by the actual interval.
    /// The first step after initialization or reset has zero derivative.
    Calculated,
}

/// One cycle's input. Time is supplied by the caller, not measured here.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Sample {
    pub error: i32,
    /// Elapsed microseconds since the last accepted step (or external origin).
    pub elapsed_us: u32,
    pub derivative: Derivative,
}

/// Requested gain transition, selected through separate public entry points.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TransitionPolicy {
    PreserveIntegral,
    TrackUnsaturated,
}

/// Result of a gain transition. Fallbacks always preserve the integral,
/// except for the required zero-state behavior when Ki is disabled or enabled.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TransitionOutcome {
    Preserved,
    Tracked,
    TrackingUnnecessary,
    TrackingUnavailableIntegral,
    TrackingUnavailableSaturation,
    TrackingUnavailableBounds,
}

/// Observation of the gain transition after the old cycle's normal integration.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Transition {
    pub previous_gains: Gains,
    pub old_unsaturated: i128,
    pub old_output: i32,
    pub policy: TransitionPolicy,
    pub outcome: TransitionOutcome,
    /// Integral numerator after normal integration, in the old denominator.
    pub old_integral_numerator: i128,
    /// The numerator after rescaling, before any explicit tracking adjustment.
    pub preserved_numerator: i128,
    /// Tracking adjustment, in units of the new integral numerator.
    pub tracking_offset_numerator: i128,
}

/// Coherent result of one accepted step, in the caller's units.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Snapshot {
    pub gains: Gains,
    pub sample: Sample,
    pub effective_limits: Limits,
    pub p: i64,
    pub i: i32,
    pub d: i128,
    pub unsaturated: i128,
    pub output: i32,
    pub integral_numerator: i128,
    pub integral_denominator: i128,
    /// The unbounded candidate exceeded configured integral bounds.
    pub integral_clamped: bool,
    /// The integral candidate was restricted by the effective output bounds.
    pub anti_windup_active: bool,
    /// The wide sum was changed by output clamping.
    pub saturated: bool,
    /// None for ordinary steps. During transitions integral limiting flags
    /// describe the old-gain integration, and output saturation the new command.
    pub transition: Option<Transition>,
}

/// Stateful regulator. Zero gains select P, PI, PD, PID or zero control.
///
/// The caller owns feedback polarity, the time origin, sample acceptance
/// timestamps, actuator safety and physical gain selection.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Pid {
    config: PidConfig,
    last: Option<Snapshot>,
}

impl Pid {
    /// Validate the complete configuration before creating a zero-state PID.
    pub fn new(config: PidConfig) -> Result<Self, PidError> {
        config.validate()?;
        Ok(Self { config, last: None })
    }

    pub const fn config(&self) -> PidConfig {
        self.config
    }

    /// The last accepted result, or None before any accepted step.
    pub const fn last_snapshot(&self) -> Option<&Snapshot> {
        self.last.as_ref()
    }

    /// Clear integration, previous accepted error and observation.
    /// The caller must establish a new time origin before the next step.
    pub fn reset(&mut self) {
        self.last = None;
    }

    /// Evaluate using the configured output limits.
    pub fn step(&mut self, sample: Sample) -> Result<Snapshot, PidError> {
        self.step_with_limits(sample, self.config.output_limits)
    }

    /// Evaluate using a nonempty subinterval of the configured output limits.
    ///
    /// Rejected inputs never consume elapsed time or alter the last result.
    /// The caller must advance its reference timestamp only on success.
    pub fn step_with_limits(
        &mut self,
        sample: Sample,
        effective_limits: Limits,
    ) -> Result<Snapshot, PidError> {
        let result = self.evaluate_step(sample, effective_limits)?;
        self.last = Some(result);
        Ok(result)
    }

    /// Atomically change gains as part of one accepted step. The old gains
    /// integrate the interval once; new gains apply to the returned command.
    /// This preservation-only entry point is intended for automatic adaptation.
    pub fn update_gains(
        &mut self,
        gains: Gains,
        sample: Sample,
        effective_limits: Limits,
    ) -> Result<Snapshot, PidError> {
        self.transition(
            gains,
            sample,
            effective_limits,
            TransitionPolicy::PreserveIntegral,
        )
    }

    /// Explicit, manual unsaturated-output tracking. Never use this entry point
    /// for automatic adaptation. An infeasible request falls back to preservation.
    pub fn update_gains_bumpless(
        &mut self,
        gains: Gains,
        sample: Sample,
        effective_limits: Limits,
    ) -> Result<Snapshot, PidError> {
        self.transition(
            gains,
            sample,
            effective_limits,
            TransitionPolicy::TrackUnsaturated,
        )
    }

    fn transition(
        &mut self,
        gains: Gains,
        sample: Sample,
        effective_limits: Limits,
        policy: TransitionPolicy,
    ) -> Result<Snapshot, PidError> {
        if !gains.is_valid() {
            return Err(PidError::InvalidGain);
        }
        let old = self.evaluate_step(sample, effective_limits)?;
        let (p, d) = self.terms(gains, sample);
        let denominator = i128::from(gains.ki.denominator) * MICROS_PER_SECOND;
        let integral_enabled = old.gains.ki.numerator != 0 && gains.ki.numerator != 0;
        // Quotient/remainder decomposition avoids a potentially overflowing
        // full-width product. Truncation preserves the whole output contribution.
        let preserved = if integral_enabled {
            let old_denominator = old.integral_denominator;
            (old.integral_numerator / old_denominator) * denominator
                + (old.integral_numerator % old_denominator) * denominator / old_denominator
        } else {
            0
        };
        let pd = i128::from(p) + d;
        let provisional = pd + preserved / denominator;
        let mut numerator = preserved;
        let mut outcome = TransitionOutcome::Preserved;
        if policy == TransitionPolicy::TrackUnsaturated {
            if !integral_enabled {
                outcome = TransitionOutcome::TrackingUnavailableIntegral;
            } else if old.saturated || effective_limits.clamp_wide(provisional) != provisional {
                outcome = TransitionOutcome::TrackingUnavailableSaturation;
            } else if (old.gains.kp == gains.kp && old.gains.kd == gains.kd)
                || provisional == old.unsaturated
            {
                outcome = TransitionOutcome::TrackingUnnecessary;
            } else {
                let tracking = old.unsaturated - pd;
                let bounds = self.config.integral_limits;
                if bounds.clamp_wide(tracking) == tracking {
                    numerator = tracking * denominator;
                    outcome = TransitionOutcome::Tracked;
                } else {
                    outcome = TransitionOutcome::TrackingUnavailableBounds;
                }
            }
        }
        let i = (numerator / denominator) as i32;
        let unsaturated = pd + i128::from(i);
        let output = effective_limits.clamp_wide(unsaturated) as i32;
        let result = Snapshot {
            gains,
            p,
            i,
            d,
            unsaturated,
            output,
            integral_numerator: numerator,
            integral_denominator: denominator,
            saturated: i128::from(output) != unsaturated,
            transition: Some(Transition {
                previous_gains: old.gains,
                old_unsaturated: old.unsaturated,
                old_output: old.output,
                policy,
                outcome,
                old_integral_numerator: old.integral_numerator,
                preserved_numerator: preserved,
                tracking_offset_numerator: numerator - preserved,
            }),
            ..old
        };
        self.config.gains = gains;
        self.last = Some(result);
        Ok(result)
    }

    fn evaluate_step(
        &self,
        sample: Sample,
        effective_limits: Limits,
    ) -> Result<Snapshot, PidError> {
        if sample.elapsed_us < self.config.min_dt_us || sample.elapsed_us > self.config.max_dt_us {
            return Err(PidError::InvalidInterval);
        }
        if !self.config.output_limits.contains(effective_limits) {
            return Err(PidError::InvalidEffectiveLimits);
        }

        let gains = self.config.gains;
        let (p, d) = self.terms(gains, sample);

        // See docs/pid-design.md for the full-domain bounds. J is < 2^82
        // in magnitude and one increment is < 2^94. The wide sum fits i128.
        let denominator = i128::from(gains.ki.denominator) * MICROS_PER_SECOND;
        let previous = self.last.as_ref().map_or(0, |last| last.integral_numerator);
        let increment = i128::from(gains.ki.numerator)
            * i128::from(sample.error)
            * i128::from(sample.elapsed_us);
        let raw = previous + increment;
        let bounds = self.config.integral_limits;
        let bounded = raw.clamp(
            i128::from(bounds.min) * denominator,
            i128::from(bounds.max) * denominator,
        );

        // Clamp the wide thresholds BEFORE converting to numerator units.
        // This also permits inward movement if limits have tightened.
        let pd = i128::from(p) + d;
        let numerator = if increment > 0 {
            let ceiling = bounds.clamp_wide(i128::from(effective_limits.max) - pd) * denominator;
            bounded.min(previous.max(ceiling))
        } else if increment < 0 {
            let floor = bounds.clamp_wide(i128::from(effective_limits.min) - pd) * denominator;
            bounded.max(previous.min(floor))
        } else {
            bounded
        };

        // The numerator was bounded to inclusive i32 output endpoints.
        let i = (numerator / denominator) as i32;
        let unsaturated = pd + i128::from(i);
        // Narrow only after clamping to an inclusive i32 interval.
        let output = effective_limits.clamp_wide(unsaturated) as i32;
        Ok(Snapshot {
            gains,
            sample,
            effective_limits,
            p,
            i,
            d,
            unsaturated,
            output,
            integral_numerator: numerator,
            integral_denominator: denominator,
            integral_clamped: raw != bounded,
            anti_windup_active: bounded != numerator,
            saturated: i128::from(output) != unsaturated,
            transition: None,
        })
    }

    fn terms(&self, gains: Gains, sample: Sample) -> (i64, i128) {
        let p = gains.kp.apply(sample.error);
        let d = match sample.derivative {
            Derivative::External(rate) => i128::from(gains.kd.apply(rate)),
            Derivative::Calculated => self.last.as_ref().map_or(0, |last| {
                // All subtraction and scaling are wide before the single division.
                let difference = i128::from(sample.error) - i128::from(last.sample.error);
                i128::from(gains.kd.numerator) * difference * MICROS_PER_SECOND
                    / (i128::from(gains.kd.denominator) * i128::from(sample.elapsed_us))
            }),
        };
        (p, d)
    }
}
