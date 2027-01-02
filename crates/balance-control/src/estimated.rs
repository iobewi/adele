//! ATT-08: explicit estimator-owned balance control, with no hardware authority.
use crate::{Attitude, BalanceController, Config, Fault, Gain, VelocityCommand};
use attitude_estimator::{
    AttitudeEstimator, AttitudeSnapshot, Calibration, ControlEstimate, DroppedSample,
    EstimatorConfig, EstimatorFault, EstimatorState, EstimatorUpdate, Immobility,
    ImmobilizationAssertion, InertialSample, Mounting, GYRO_ONLY_LIMIT_US,
};
use pid_core::{Limits, Snapshot};

/// Frozen estimator/control-projection budget, not the entire PID/driver period.
pub const ESTIMATOR_BUDGET_US: u64 = 250;
/// Maximum entry-to-final-check time for the armed software control cycle.
/// Acquisition, scheduling, physical output and an independent watchdog
/// remain the firmware's responsibility.
pub const CONTROL_BUDGET_US: u64 = 250;

/// No default physical envelope: the caller must explicitly supply the
/// lateral component limit on the public unit vector, in Q30 (sin of lateral
/// inclination). This avoids another CORDIC or square root in the hot path.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EstimatePolicy {
    pub max_abs_lateral_up_q30: u32,
    /// Conditional only: caller has separately qualified reference error,
    /// residual gyro bounds, motion envelope and sampling error.
    pub allow_qualified_gyro_only: bool,
}

/// Explicit caller assertion, not a certificate or a hardware enable.
/// Firmware must establish real timing (including cold paths), polarity,
/// physical envelope, independent watchdog and motor inhibition beforehand.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ArmAuthorization(());
impl ArmAuthorization {
    pub const fn caller_asserts_runtime_and_physical_qualification() -> Self {
        Self(())
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EstimatedFault {
    Controller(Fault),
    IncompatibleTiming,
    InvalidEnvelope,
    UnqualifiedContinuation,
    Estimator(EstimatorFault),
    EstimateNotReady,
    ReferenceNotReady,
    GeometryUnavailable,
    NotUpright,
    ExcessiveLateralTilt,
    GyroOnlyNotAllowed,
    GyroOnlyBudgetUnavailable,
    ClockRegression,
    StaleEstimate,
    EstimatorDeadline,
    ControlDeadline,
}

/// No command is generated from dropped observations or while disarmed.
/// In particular, Dropped is not a synthetic zero-velocity update.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EstimatedCycle {
    Observed(EstimatorUpdate),
    Dropped(DroppedSample),
    Command(VelocityCommand),
}

/// Owns both state machines; no mutable estimator/controller escape hatch and
/// no API accepting a caller-constructed ControlEstimate as trusted data.
/// The legacy BalanceController remains independently available.
pub struct EstimatedBalanceController {
    estimator: AttitudeEstimator,
    controller: BalanceController,
    policy: EstimatePolicy,
    fault: Option<EstimatedFault>,
    last_now_us: Option<u64>,
    // Last accepted timestamp at arming or after a successful control cycle.
    watchdog_sample_us: Option<u64>,
    watchdog_gyro_origin_us: Option<u64>,
}

impl EstimatedBalanceController {
    pub fn new(
        config: Config,
        estimator: EstimatorConfig,
        calibration: Calibration,
        mounting: Mounting,
        policy: EstimatePolicy,
    ) -> Result<Self, EstimatedFault> {
        let controller = BalanceController::new(config).map_err(EstimatedFault::Controller)?;
        Self::build(controller, config, estimator, calibration, mounting, policy)
    }

    pub fn new_with_pid(
        config: Config,
        estimator: EstimatorConfig,
        calibration: Calibration,
        mounting: Mounting,
        policy: EstimatePolicy,
        ki: Gain,
        integral_limits: Limits,
    ) -> Result<Self, EstimatedFault> {
        let controller = BalanceController::new_with_pid(config, ki, integral_limits)
            .map_err(EstimatedFault::Controller)?;
        Self::build(controller, config, estimator, calibration, mounting, policy)
    }

    fn build(
        controller: BalanceController,
        config: Config,
        estimator: EstimatorConfig,
        calibration: Calibration,
        mounting: Mounting,
        policy: EstimatePolicy,
    ) -> Result<Self, EstimatedFault> {
        if policy.max_abs_lateral_up_q30 >= (1 << 30) || config.max_abs_angle_mdeg >= 90_000 {
            return Err(EstimatedFault::InvalidEnvelope);
        }
        if policy.allow_qualified_gyro_only && estimator.qualified_gyro_bounds.is_none() {
            return Err(EstimatedFault::UnqualifiedContinuation);
        }
        let timing = estimator.timing;
        let max = if policy.allow_qualified_gyro_only {
            timing.hard_max_us()
        } else {
            timing.normal_max_us()
        };
        // Require an explicit compatible interval and watchdog. The controller
        // may be stricter than the estimator; it never widens either domain.
        if config.min_interval_us < u64::from(timing.min_us())
            || config.max_interval_us > u64::from(max)
            || config.max_sample_age_us < config.max_interval_us
            || config.max_sample_age_us > u64::from(timing.hard_max_us())
        {
            return Err(EstimatedFault::IncompatibleTiming);
        }
        Ok(Self {
            estimator: AttitudeEstimator::new(estimator, calibration, mounting),
            controller,
            policy,
            fault: None,
            last_now_us: None,
            watchdog_sample_us: None,
            watchdog_gyro_origin_us: None,
        })
    }

    pub const fn is_armed(&self) -> bool {
        self.controller.is_armed()
    }

    pub const fn fault(&self) -> Option<EstimatedFault> {
        self.fault
    }

    pub fn control_estimate(&self) -> ControlEstimate {
        self.estimator.control_estimate()
    }

    pub fn snapshot(&self) -> AttitudeSnapshot {
        self.estimator.snapshot()
    }

    pub fn pid_snapshot(&self) -> Option<&Snapshot> {
        self.controller.pid_snapshot()
    }

    /// Disarm without clearing the supervisory fault or renewing the
    /// estimator's gyro-only budget. Reset is explicit and requires reinit.
    pub fn disarm(&mut self) {
        self.controller.disarm();
        self.watchdog_sample_us = None;
        self.watchdog_gyro_origin_us = None;
    }

    pub fn reset(&mut self) {
        self.disarm();
        self.estimator.reset();
        self.fault = None;
        self.last_now_us = None;
    }

    /// No old estimate is relabelled with new calibration.
    pub fn replace_calibration(&mut self, calibration: Calibration) {
        self.estimator.replace_calibration(calibration);
        let _: Result<(), _> = self.fail(EstimatedFault::Estimator(
            EstimatorFault::CalibrationChanged,
        ));
    }

    pub fn begin_initialization(&mut self, assertion: ImmobilizationAssertion) -> bool {
        self.fault.is_none() && !self.is_armed() && self.estimator.begin_initialization(assertion)
    }

    pub fn initialize_sample(
        &mut self,
        sample: &InertialSample,
        assertion: Immobility,
        now_us: u64,
    ) -> Result<EstimatorUpdate, EstimatedFault> {
        self.check_clock(now_us)?;
        if self.is_armed() {
            return self.fail(EstimatedFault::EstimateNotReady);
        }
        if sample.sample_time.us() > now_us {
            return self.fail(EstimatedFault::ClockRegression);
        }
        let result = self.estimator.initialize_sample(sample, assertion);
        if let EstimatorUpdate::Fault(e) = result {
            return self.fail(EstimatedFault::Estimator(e));
        }
        Ok(result)
    }

    fn fail<T>(&mut self, error: EstimatedFault) -> Result<T, EstimatedFault> {
        if self.fault.is_none() {
            self.fault = Some(error);
        }
        self.disarm();
        Err(self.fault.unwrap_or(error))
    }

    fn check_clock(&mut self, now_us: u64) -> Result<(), EstimatedFault> {
        if let Some(fault) = self.fault {
            return Err(fault);
        }
        if self.last_now_us.is_some_and(|last| now_us < last) {
            return self.fail(EstimatedFault::ClockRegression);
        }
        self.last_now_us = Some(now_us);
        Ok(())
    }

    fn check_age(&self, sample_us: u64, now_us: u64) -> Result<(), EstimatedFault> {
        let age = now_us
            .checked_sub(sample_us)
            .ok_or(EstimatedFault::ClockRegression)?;
        if age > self.controller.config.max_sample_age_us {
            return Err(EstimatedFault::StaleEstimate);
        }
        Ok(())
    }

    fn check_episode(origin_us: Option<u64>, now_us: u64) -> Result<(), EstimatedFault> {
        if let Some(origin) = origin_us {
            let elapsed = now_us
                .checked_sub(origin)
                .ok_or(EstimatedFault::ClockRegression)?;
            if elapsed >= GYRO_ONLY_LIMIT_US {
                return Err(EstimatedFault::Estimator(EstimatorFault::GyroOnlyTimeout));
            }
        }
        Ok(())
    }

    /// Call independently of IMU arrivals, with the same monotonic clock.
    /// A later valid sample cannot clear an expired watchdog.
    pub fn watchdog(&mut self, now_us: u64) -> Result<(), EstimatedFault> {
        self.check_clock(now_us)?;
        if let Err(fault) = Self::check_episode(self.watchdog_gyro_origin_us, now_us) {
            return self.fail(fault);
        }
        if let Some(t) = self.watchdog_sample_us {
            if let Err(fault) = self.check_age(t, now_us) {
                return self.fail(fault);
            }
        }
        Ok(())
    }

    fn checked_attitude(
        &self,
        estimate: ControlEstimate,
        now_us: u64,
        arming: bool,
    ) -> Result<Attitude, EstimatedFault> {
        if let Some(fault) = estimate.fault {
            return Err(EstimatedFault::Estimator(fault));
        }
        match estimate.state {
            EstimatorState::Valid => {
                if arming && !estimate.reference_ready {
                    return Err(EstimatedFault::ReferenceNotReady);
                }
            }
            EstimatorState::GyroOnly => {
                if arming || !self.policy.allow_qualified_gyro_only {
                    return Err(EstimatedFault::GyroOnlyNotAllowed);
                }
                if !estimate.gyro_only_budget_available {
                    return Err(EstimatedFault::GyroOnlyBudgetUnavailable);
                }
            }
            _ => return Err(EstimatedFault::EstimateNotReady),
        }
        let time = estimate
            .sample_time
            .ok_or(EstimatedFault::EstimateNotReady)?;
        self.check_age(time.us(), now_us)?;
        let [_, y, _] = estimate.up_q30.ok_or(EstimatedFault::GeometryUnavailable)?;
        let (pitch, rate) = estimate
            .pitch_and_rate
            .and_then(Result::ok)
            .ok_or(EstimatedFault::GeometryUnavailable)?;
        if estimate.upright_hemisphere != Some(true) {
            return Err(EstimatedFault::NotUpright);
        }
        if y.unsigned_abs() > self.policy.max_abs_lateral_up_q30 {
            return Err(EstimatedFault::ExcessiveLateralTilt);
        }
        if pitch.unsigned_abs() > self.controller.config.max_abs_angle_mdeg as u32 {
            return Err(EstimatedFault::Controller(Fault::ExcessiveTilt));
        }
        Ok(Attitude {
            angle_mdeg: pitch,
            gyro_mdeg_s: rate,
            sample_us: time.us(),
        })
    }

    /// Refusals while disarmed do not mutate the PID or establish an origin.
    /// Repeated arm while already armed only checks the watchdog; it cannot
    /// renew the estimator episode or the controller's history.
    pub fn arm(&mut self, now_us: u64, _: ArmAuthorization) -> Result<(), EstimatedFault> {
        self.watchdog(now_us)?;
        if self.is_armed() {
            return Ok(());
        }
        let attitude = self.checked_attitude(self.estimator.control_estimate(), now_us, true)?;
        self.controller.arm().map_err(EstimatedFault::Controller)?;
        self.watchdog_sample_us = Some(attitude.sample_us);
        Ok(())
    }

    /// One actual observation, with a caller-provided monotonic microsecond
    /// clock read at entry, after estimator/projection, and before returning
    /// a command. Both estimator/projection and full software-cycle elapsed
    /// budgets are inclusive. No timer-derived sample or hardware action.
    /// The caller must independently enforce the scheduling/motor watchdog;
    /// reading time here is not a hard preemption mechanism or a WCET proof.
    pub fn update(
        &mut self,
        sample: &InertialSample,
        clock_us: impl FnMut() -> u64,
    ) -> Result<EstimatedCycle, EstimatedFault> {
        self.update_with_reference(sample, clock_us, 0)
    }

    /// Same estimator and timing guards as update; only the PID error changes.
    pub fn update_with_reference(
        &mut self,
        sample: &InertialSample,
        mut clock_us: impl FnMut() -> u64,
        reference_mdeg: i32,
    ) -> Result<EstimatedCycle, EstimatedFault> {
        let start = clock_us();
        self.watchdog(start)?;
        if sample.sample_time.us() > start {
            return self.fail(EstimatedFault::ClockRegression);
        }
        let result = self.estimator.update(sample);
        if let EstimatorUpdate::Fault(e) = result {
            return self.fail(EstimatedFault::Estimator(e));
        }
        if !self.is_armed() {
            return Ok(EstimatedCycle::Observed(result));
        }
        let estimate = match result {
            EstimatorUpdate::Accepted(_) => Some(self.estimator.control_estimate()),
            EstimatorUpdate::Dropped(_) => None,
            _ => return self.fail(EstimatedFault::EstimateNotReady),
        };
        let projected_at = clock_us();
        self.watchdog(projected_at)?;
        if projected_at - start > ESTIMATOR_BUDGET_US {
            return self.fail(EstimatedFault::EstimatorDeadline);
        }
        let Some(estimate) = estimate else {
            if let EstimatorUpdate::Dropped(reason) = result {
                return Ok(EstimatedCycle::Dropped(reason));
            }
            return self.fail(EstimatedFault::EstimateNotReady);
        };
        let attitude = match self.checked_attitude(estimate, projected_at, false) {
            Ok(attitude) => attitude,
            Err(error) => return self.fail(error),
        };
        // Include the interval from the arming anchor, even before the
        // legacy PID's first zero-output cycle. No dropped-sample credit.
        let Some(interval) = self
            .watchdog_sample_us
            .and_then(|t| attitude.sample_us.checked_sub(t))
        else {
            return self.fail(EstimatedFault::ClockRegression);
        };
        if interval < self.controller.config.min_interval_us
            || interval > self.controller.config.max_interval_us
        {
            return self.fail(EstimatedFault::Controller(Fault::BadSampleInterval));
        }
        let next_gyro_origin = self.estimator.control_gyro_only_origin().map(|t| t.us());
        if estimate.state == EstimatorState::GyroOnly && next_gyro_origin.is_none() {
            return self.fail(EstimatedFault::GyroOnlyBudgetUnavailable);
        }
        if let Err(error) = Self::check_episode(next_gyro_origin, projected_at) {
            return self.fail(error);
        }
        let command =
            match self
                .controller
                .update_with_reference(attitude, projected_at, reference_mdeg)
            {
                Ok(command) => command,
                Err(error) => return self.fail(EstimatedFault::Controller(error)),
            };
        let finished_at = clock_us();
        self.watchdog(finished_at)?;
        if let Err(error) = self.check_age(attitude.sample_us, finished_at) {
            return self.fail(error);
        }
        if let Err(error) = Self::check_episode(next_gyro_origin, finished_at) {
            return self.fail(error);
        }
        if finished_at - start > CONTROL_BUDGET_US {
            return self.fail(EstimatedFault::ControlDeadline);
        }
        self.watchdog_sample_us = Some(attitude.sample_us);
        self.watchdog_gyro_origin_us = next_gyro_origin;
        Ok(EstimatedCycle::Command(command))
    }
}
