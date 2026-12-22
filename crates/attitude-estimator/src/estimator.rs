//! ATT-07 lifecycle. No motor control; all physical bounds are caller-qualified.
use crate::{
    AccelReference, AccelReferenceError, BodyAngularVelocity, Calibration, Corrected, FusionConfig,
    FusionError, HintPolicy, HintStatus, Immobility, ImmobilizationAssertion, InertialSample,
    Mounting, PitchError, PredictionError, SampleTime, Unavailable, UpDirection,
    ACCEL_NORM_TOLERANCE_UG, ACCEL_RANGE_LIMIT_UG, MAX_CORRECTED_SPECIFIC_FORCE_UG,
    MAX_INTERVAL_DOMAIN_US, MIN_INTERVAL_DOMAIN_US, MIN_REFERENCE_SCORE_Q16, NORM_SCORE_FULL_Q16,
    ONE_G_UG,
};

pub const INITIALIZATION_US: u64 = 200_000;
pub const INITIALIZATION_MAX_SAMPLES: u32 = 401;
pub const RECOVERY_CONFIRM_US: u64 = 50_000;
pub const RECOVERY_RAMP_US: u64 = 500_000;
pub const REFERENCE_READY_US: u64 = 200_000;
pub const GYRO_ONLY_LIMIT_US: u64 = 500_000;
pub const GYRO_ONLY_ERROR_LIMIT_UDEG: u64 = 1_100_000;
/// Conservative per-step numerical allocation from the N4 one-step criterion.
/// Conditional on the admitted prediction domain; not a physical error proof.
pub const NUMERICAL_STEP_ALLOWANCE_UDEG: u64 = 1_000;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EstimatorState {
    Uninitialized,
    Initializing,
    Valid,
    GyroOnly,
    Invalid,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EstimatorConfigError {
    Timing,
    ResidualGyroBound,
}

/// Normal timing may be narrowed; exceptional gaps never exceed 10 ms.
/// Default normal interval is 1..=5 ms, not an assumed fixed frequency.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EstimatorTiming {
    min_us: u32,
    normal_max_us: u32,
    hard_max_us: u32,
}
impl EstimatorTiming {
    pub const REFERENCE: Self = Self {
        min_us: 1000,
        normal_max_us: 5000,
        hard_max_us: 10000,
    };
    pub fn new(
        min_us: u32,
        normal_max_us: u32,
        hard_max_us: u32,
    ) -> Result<Self, EstimatorConfigError> {
        if min_us < MIN_INTERVAL_DOMAIN_US
            || normal_max_us > 5000
            || hard_max_us > MAX_INTERVAL_DOMAIN_US
            || min_us > normal_max_us
            || normal_max_us > hard_max_us
        {
            return Err(EstimatorConfigError::Timing);
        }
        Ok(Self {
            min_us,
            normal_max_us,
            hard_max_us,
        })
    }
    pub const fn min_us(self) -> u32 {
        self.min_us
    }
    pub const fn normal_max_us(self) -> u32 {
        self.normal_max_us
    }
    pub const fn hard_max_us(self) -> u32 {
        self.hard_max_us
    }
}

/// Explicit caller assertion of independently qualified residual gyro error
/// and angular acceleration bounds over the admitted motion envelope. Zero is
/// an actual bound, not a sentinel for unknown. Absence disables exceptional
/// bridging and any conditional gyro-only continuation claim.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct QualifiedGyroBounds {
    residual_mdeg_s: u32,
    acceleration_mdeg_s2: u32,
}
impl QualifiedGyroBounds {
    pub fn new(
        residual_mdeg_s: u32,
        acceleration_mdeg_s2: u32,
    ) -> Result<Self, EstimatorConfigError> {
        if residual_mdeg_s > 2000 {
            return Err(EstimatorConfigError::ResidualGyroBound);
        }
        Ok(Self {
            residual_mdeg_s,
            acceleration_mdeg_s2,
        })
    }
    pub const fn residual_mdeg_s(self) -> u32 {
        self.residual_mdeg_s
    }
    pub const fn acceleration_mdeg_s2(self) -> u32 {
        self.acceleration_mdeg_s2
    }
    fn charge(self, dt: u32) -> u64 {
        // ceil(b*dt/1000) and ceil(A*dt^2/(2e9)) in microdegrees.
        // u32::MAX * 10000^2 < 2^59. Each term rounded upward.
        let dt = u64::from(dt);
        (u64::from(self.residual_mdeg_s) * dt).div_ceil(1000)
            + (u64::from(self.acceleration_mdeg_s2) * dt * dt).div_ceil(2_000_000_000)
            + NUMERICAL_STEP_ALLOWANCE_UDEG
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EstimatorConfig {
    pub fusion: FusionConfig,
    pub timing: EstimatorTiming,
    pub qualified_gyro_bounds: Option<QualifiedGyroBounds>,
}
impl Default for EstimatorConfig {
    fn default() -> Self {
        Self {
            fusion: FusionConfig::default(),
            timing: EstimatorTiming::REFERENCE,
            qualified_gyro_bounds: None,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum InitializationRejection {
    ImmobilizationInterrupted,
    GyroUnavailable(Unavailable),
    AccelUnavailable(Unavailable),
    GyroNorm,
    AccelNorm,
    AccelRange,
    Interval,
    SampleLimit,
    InsufficientConfidence,
    Reference(AccelReferenceError),
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EstimatorFault {
    ClockRegression,
    GapTooLong,
    ExceptionalGapUnqualified,
    GyroUnavailable(Unavailable),
    Prediction(PredictionError),
    Fusion(FusionError),
    GyroOnlyTimeout,
    GyroOnlyErrorBudget,
    CalibrationChanged,
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DroppedSample {
    Duplicate,
    TooSoon,
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EstimatorUpdate {
    Initializing,
    Accepted(EstimatorState),
    Dropped(DroppedSample),
    InitializationRejected(InitializationRejection),
    Fault(EstimatorFault),
    NotReady,
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReferenceStatus {
    Available,
    Unavailable(AccelReferenceError),
    /// No reference evaluated for this exceptional interval.
    ExceptionalInterval,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Accepted {
    up: UpDirection,
    gyro: BodyAngularVelocity,
    time: SampleTime,
    raw: u32,
    effective: u32,
    hint: Option<HintStatus>,
    reference: ReferenceStatus,
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Episode {
    origin: SampleTime,
    charged_udeg: u64,
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Window {
    first: SampleTime,
    last: SampleTime,
    count: u32,
    sums: [i64; 3],
    min: [i32; 3],
    max: [i32; 3],
}

/// Snapshot of the last accepted data, separately from current lifecycle state.
/// A retained snapshot in Invalid is diagnostic only. No motor authorization.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AttitudeSnapshot {
    pub state: EstimatorState,
    pub fault: Option<EstimatorFault>,
    pub sample_time: Option<SampleTime>,
    pub up_q30: Option<[i32; 3]>,
    pub upright_hemisphere: Option<bool>,
    pub pitch_and_rate: Option<Result<(i32, i32), PitchError>>,
    pub corrected_gyro_mdeg_s: Option<[i32; 3]>,
    pub raw_score_q16: u32,
    pub effective_score_q16: u32,
    pub reference: Option<ReferenceStatus>,
    pub hint_status: Option<HintStatus>,
    pub recovery_confirmation_us: u64,
    pub recovery_ramp_us: u64,
    pub ready_duration_us: u64,
    /// Reference confidence readiness only, not arming eligibility.
    pub reference_ready: bool,
    pub gyro_only_elapsed_us: Option<u64>,
    pub gyro_only_remaining_us: Option<u64>,
    /// Conditional propagation allowance consumed; None if unqualified.
    pub gyro_only_error_udeg: Option<u64>,
    /// Conditional budget availability only. ATT-08 must independently check
    /// freshness, geometry, controller timing, arming and physical bounds.
    pub gyro_only_budget_available: bool,
    pub calibration: Calibration,
}
impl AttitudeSnapshot {
    /// Freshness alone is not validity or arming authority. Invalid and
    /// uninitialized snapshots are never usable, even if a time is retained.
    pub fn is_fresh(&self, now: SampleTime, max_age_us: u64) -> bool {
        matches!(self.state, EstimatorState::Valid | EstimatorState::GyroOnly)
            && self
                .sample_time
                .and_then(|t| now.elapsed_since(t))
                .is_some_and(|age| age <= max_age_us)
    }
}

/// Minimal control-facing projection of the last accepted Q40 estimate.
/// Includes geometry for lateral/hemisphere checks, but not calibration,
/// raw gyro, confidence diagnostics or recovery counters. All fields are
/// derived from the same accepted timestamp. No motor authorization.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ControlEstimate {
    pub state: EstimatorState,
    pub fault: Option<EstimatorFault>,
    pub sample_time: Option<SampleTime>,
    pub up_q30: Option<[i32; 3]>,
    pub upright_hemisphere: Option<bool>,
    pub pitch_and_rate: Option<Result<(i32, i32), PitchError>>,
    pub reference_ready: bool,
    pub gyro_only_budget_available: bool,
}

impl ControlEstimate {
    /// Identical freshness contract to the full diagnostic snapshot.
    pub fn is_fresh(&self, now: SampleTime, max_age_us: u64) -> bool {
        matches!(self.state, EstimatorState::Valid | EstimatorState::GyroOnly)
            && self
                .sample_time
                .and_then(|t| now.elapsed_since(t))
                .is_some_and(|age| age <= max_age_us)
    }
}

/// Allocation-free estimator. Initialization must be explicitly started and
/// asserted stationary for every sample. ATT-08 owns controller eligibility.
pub struct AttitudeEstimator {
    config: EstimatorConfig,
    calibration: Calibration,
    mounting: Mounting,
    state: EstimatorState,
    fault: Option<EstimatorFault>,
    accepted: Option<Accepted>,
    // Diagnostic clock ordering only; never used as the propagation origin.
    last_observed: Option<SampleTime>,
    window: Option<Window>,
    episode: Option<Episode>,
    confirmation: Option<SampleTime>,
    ramp: Option<SampleTime>,
    ready_since: Option<SampleTime>,
}

impl AttitudeEstimator {
    pub const fn new(
        config: EstimatorConfig,
        calibration: Calibration,
        mounting: Mounting,
    ) -> Self {
        Self {
            config,
            calibration,
            mounting,
            state: EstimatorState::Uninitialized,
            fault: None,
            accepted: None,
            last_observed: None,
            window: None,
            episode: None,
            confirmation: None,
            ramp: None,
            ready_since: None,
        }
    }
    pub const fn state(&self) -> EstimatorState {
        self.state
    }
    pub const fn config(&self) -> EstimatorConfig {
        self.config
    }
    pub const fn calibration(&self) -> Calibration {
        self.calibration
    }
    pub const fn mounting(&self) -> Mounting {
        self.mounting
    }

    /// Explicit reset discards temporal/fusion history, keeps config/calibration/mounting.
    pub fn reset(&mut self) {
        *self = Self::new(self.config, self.calibration, self.mounting);
    }
    /// Installing calibration requires a fresh explicit reset/initialization.
    /// Old data is cleared rather than relabelled with new calibration.
    pub fn replace_calibration(&mut self, calibration: Calibration) {
        *self = Self::new(self.config, calibration, self.mounting);
        self.fail(EstimatorFault::CalibrationChanged);
    }
    pub fn begin_initialization(&mut self, _: ImmobilizationAssertion) -> bool {
        if self.state != EstimatorState::Uninitialized {
            return false;
        }
        self.state = EstimatorState::Initializing;
        true
    }

    fn fail(&mut self, fault: EstimatorFault) -> EstimatorUpdate {
        self.state = EstimatorState::Invalid;
        self.fault = Some(fault);
        EstimatorUpdate::Fault(fault)
    }
    fn reject_initialization(&mut self, reason: InitializationRejection) -> EstimatorUpdate {
        self.window = None;
        self.state = EstimatorState::Uninitialized;
        EstimatorUpdate::InitializationRejected(reason)
    }

    pub fn initialize_sample(
        &mut self,
        sample: &InertialSample,
        assertion: Immobility,
    ) -> EstimatorUpdate {
        if let Some(fault) = self.fault {
            return EstimatorUpdate::Fault(fault);
        }
        if self.state != EstimatorState::Initializing {
            return EstimatorUpdate::NotReady;
        }
        if assertion != Immobility::Maintained {
            return self.reject_initialization(InitializationRejection::ImmobilizationInterrupted);
        }
        let now = sample.sample_time;
        if let Some(w) = self.window {
            let Some(dt) = now.elapsed_since(w.last) else {
                return self.fail(EstimatorFault::ClockRegression);
            };
            if dt < u64::from(self.config.timing.min_us)
                || dt > u64::from(self.config.timing.normal_max_us)
            {
                return self.reject_initialization(InitializationRejection::Interval);
            }
        }
        let body = self.calibration.correct_and_mount(sample, self.mounting);
        let gyro = match available(body.angular_velocity) {
            Ok(v) => v,
            Err(e) => {
                return self.reject_initialization(InitializationRejection::GyroUnavailable(e))
            }
        };
        let force = match available(body.specific_force) {
            Ok(v) => v.ug(),
            Err(e) => {
                return self.reject_initialization(InitializationRejection::AccelUnavailable(e))
            }
        };
        if squared_i32(gyro.mdeg_s()) > 4_000_000 {
            return self.reject_initialization(InitializationRejection::GyroNorm);
        }
        let norm2 = squared_i32(force);
        // Inclusive **physical** norm: avoid accepting an above-bound value
        // merely because its floor square root is at the threshold.
        let lower = (ONE_G_UG - ACCEL_NORM_TOLERANCE_UG) as u64;
        let upper = (ONE_G_UG + ACCEL_NORM_TOLERANCE_UG) as u64;
        if norm2 < lower * lower || norm2 > upper * upper {
            return self.reject_initialization(InitializationRejection::AccelNorm);
        }
        let mut w = self.window.unwrap_or(Window {
            first: now,
            last: now,
            count: 0,
            sums: [0; 3],
            min: force,
            max: force,
        });
        if w.count >= INITIALIZATION_MAX_SAMPLES {
            return self.reject_initialization(InitializationRejection::SampleLimit);
        }
        for (i, v) in force.into_iter().enumerate() {
            w.min[i] = w.min[i].min(v);
            w.max[i] = w.max[i].max(v);
            if w.max[i] - w.min[i] > ACCEL_RANGE_LIMIT_UG {
                return self.reject_initialization(InitializationRejection::AccelRange);
            }
            w.sums[i] += i64::from(v);
        }
        w.count += 1;
        w.last = now;
        if now.elapsed_since(w.first).unwrap_or(0) < INITIALIZATION_US {
            self.window = Some(w);
            return EstimatorUpdate::Initializing;
        }
        let mean = w.sums.map(|v| nearest_i64(v, u64::from(w.count)) as i32);
        let reference = match AccelReference::from_axes(mean, now, MAX_CORRECTED_SPECIFIC_FORCE_UG)
        {
            Ok(r) => r,
            Err(e) => return self.reject_initialization(InitializationRejection::Reference(e)),
        };
        // Initialization never trusts acceleration hints; derive confidence
        // from the actual current stationary sample against the mean seed.
        let init_config = match FusionConfig::new(self.config.fusion.tau_us(), HintPolicy::Disabled)
        {
            Ok(c) => c,
            Err(e) => return self.fail(EstimatorFault::Fusion(e)),
        };
        let a = match init_config.assess(reference.up(), &body, self.config.timing.min_us) {
            Ok(a) => a,
            Err(e) => return self.fail(EstimatorFault::Fusion(e)),
        };
        let raw = a.raw_score_q16();
        if raw < MIN_REFERENCE_SCORE_Q16 {
            return self.reject_initialization(InitializationRejection::InsufficientConfidence);
        }
        self.accepted = Some(Accepted {
            up: reference.up(),
            gyro,
            time: now,
            raw,
            effective: raw,
            hint: Some(a.hint_status()),
            reference: ReferenceStatus::Available,
        });
        self.window = None;
        self.last_observed = Some(now);
        self.state = EstimatorState::Valid;
        self.ready_since = (raw >= MIN_REFERENCE_SCORE_Q16).then_some(now);
        EstimatorUpdate::Accepted(self.state)
    }

    pub fn update(&mut self, sample: &InertialSample) -> EstimatorUpdate {
        if let Some(fault) = self.fault {
            return EstimatorUpdate::Fault(fault);
        }
        let Some(old) = self.accepted.as_ref() else {
            return EstimatorUpdate::NotReady;
        };
        let now = sample.sample_time;
        // A dropped short observation is not an accepted estimate, but its
        // timestamp is still evidence of clock order. No integration credit.
        let observed = self.last_observed.unwrap_or(old.time);
        if now < observed {
            return self.fail(EstimatorFault::ClockRegression);
        }
        if now == observed {
            return EstimatorUpdate::Dropped(DroppedSample::Duplicate);
        }
        let Some(dt) = now.elapsed_since(old.time) else {
            return self.fail(EstimatorFault::ClockRegression);
        };
        if dt == 0 {
            return EstimatorUpdate::Dropped(DroppedSample::Duplicate);
        }
        // An explicitly reported gyro fault at a NEW timestamp is fatal even
        // if the sample would otherwise be too soon. Never bridge that fault.
        let body = self.calibration.correct_and_mount(sample, self.mounting);
        let gyro = match available(body.angular_velocity) {
            Ok(v) => v,
            Err(e) => return self.fail(EstimatorFault::GyroUnavailable(e)),
        };
        if dt < u64::from(self.config.timing.min_us) {
            self.last_observed = Some(now);
            return EstimatorUpdate::Dropped(DroppedSample::TooSoon);
        }
        if dt > u64::from(self.config.timing.hard_max_us) {
            return self.fail(EstimatorFault::GapTooLong);
        }
        let dt = dt as u32;
        let exceptional = dt > self.config.timing.normal_max_us;
        if exceptional && self.config.qualified_gyro_bounds.is_none() {
            return self.fail(EstimatorFault::ExceptionalGapUnqualified);
        }

        let predicted = match old.up.predict(Corrected::Available(gyro), dt) {
            Ok(p) => p,
            Err(e) => return self.fail(EstimatorFault::Prediction(e)),
        };
        // Exceptional intervals deliberately skip reference construction.
        let assessment = if exceptional {
            None
        } else {
            match self.config.fusion.assess(predicted, &body, dt) {
                Ok(a) => Some(a),
                Err(e) => return self.fail(EstimatorFault::Fusion(e)),
            }
        };
        let raw = assessment.as_ref().map_or(0, |a| a.raw_score_ref());
        let good = raw >= MIN_REFERENCE_SCORE_Q16;
        // Transactional locals: rejected updates do not advance accepted data
        // or lifecycle timers. Keep an existing episode until requalification.
        let mut episode = self.episode;
        let mut confirmation = self.confirmation;
        let mut ramp = self.ramp;
        let mut ready_since = self.ready_since;
        let was_gyro_only = self.state == EstimatorState::GyroOnly;
        let mut next = EstimatorState::Valid;
        if !good || was_gyro_only {
            let e = episode.get_or_insert(Episode {
                origin: old.time,
                charged_udeg: 0,
            });
            if now.elapsed_since(e.origin).unwrap_or(u64::MAX) >= GYRO_ONLY_LIMIT_US {
                return self.fail(EstimatorFault::GyroOnlyTimeout);
            }
            if let Some(b) = self.config.qualified_gyro_bounds {
                e.charged_udeg = e.charged_udeg.saturating_add(b.charge(dt));
                if e.charged_udeg >= GYRO_ONLY_ERROR_LIMIT_UDEG {
                    return self.fail(EstimatorFault::GyroOnlyErrorBudget);
                }
            }
            next = EstimatorState::GyroOnly;
            ready_since = None;
            ramp = None;
            if !good {
                confirmation = None;
            } else {
                let first = *confirmation.get_or_insert(now);
                if now.elapsed_since(first).unwrap_or(0) >= RECOVERY_CONFIRM_US {
                    next = EstimatorState::Valid;
                    confirmation = None;
                    ramp = Some(now);
                }
            }
        } else if let (Some(e), Some(b)) = (&mut episode, self.config.qualified_gyro_bounds) {
            // Preserve a conservative propagation allocation through the
            // recovery ramp until requalification. Expiry is enforced on loss.
            e.charged_udeg = e.charged_udeg.saturating_add(b.charge(dt));
        }

        let scheduled = if next == EstimatorState::GyroOnly {
            0
        } else if let Some(start) = ramp {
            let elapsed = now.elapsed_since(start).unwrap_or(0).min(RECOVERY_RAMP_US);
            ((elapsed * u64::from(NORM_SCORE_FULL_Q16)) / RECOVERY_RAMP_US) as u32
        } else {
            NORM_SCORE_FULL_Q16
        };
        let (up, effective, reference, hint) = if let Some(a) = assessment.as_ref() {
            let correction = match a.correct_borrowed(scheduled) {
                Ok(c) => c,
                Err(e) => return self.fail(EstimatorFault::Fusion(e)),
            };
            (
                correction.up,
                correction.effective_score_q16,
                match a.reference() {
                    Ok(_) => ReferenceStatus::Available,
                    Err(e) => ReferenceStatus::Unavailable(e),
                },
                Some(a.hint_status()),
            )
        } else {
            (predicted, 0, ReferenceStatus::ExceptionalInterval, None)
        };
        if next == EstimatorState::Valid && effective >= MIN_REFERENCE_SCORE_Q16 {
            let first = *ready_since.get_or_insert(now);
            if now.elapsed_since(first).unwrap_or(0) >= REFERENCE_READY_US {
                episode = None;
            }
        } else {
            ready_since = None;
        }

        self.accepted = Some(Accepted {
            up,
            gyro,
            time: now,
            raw,
            effective,
            reference,
            hint,
        });
        self.state = next;
        self.last_observed = Some(now);
        self.episode = episode;
        self.confirmation = confirmation;
        self.ramp = ramp;
        self.ready_since = ready_since;
        EstimatorUpdate::Accepted(next)
    }

    /// Origin of the currently published gyro-only episode, if any.
    /// A controller watchdog can enforce the same elapsed deadline even
    /// between samples. A recovered Valid estimate has no active gyro-only
    /// publication deadline; the private episode is still retained as needed
    /// for requalification. No additional angle extraction or state mutation.
    pub fn control_gyro_only_origin(&self) -> Option<SampleTime> {
        if self.state == EstimatorState::GyroOnly {
            self.episode.map(|episode| episode.origin)
        } else {
            None
        }
    }

    /// Lightweight output for every accepted real-time control update.
    /// Computes fresh pitch and projected gyro rate once, sharing the
    /// lateral root. It never advances timestamps or uses an older angle.
    /// A retained Invalid projection is diagnostic only; callers must
    /// enforce all ATT-08 control authorization conditions.
    pub fn control_estimate(&self) -> ControlEstimate {
        let a = self.accepted.as_ref();
        let time = a.map(|v| v.time);
        let reference_ready = self.state == EstimatorState::Valid
            && time
                .zip(self.ready_since)
                .and_then(|(t, s)| t.elapsed_since(s))
                .is_some_and(|elapsed| elapsed >= REFERENCE_READY_US);
        let gyro_only_budget_available = self.state == EstimatorState::GyroOnly
            && self.config.qualified_gyro_bounds.is_some()
            && time.zip(self.episode).is_some_and(|(t, e)| {
                t.elapsed_since(e.origin)
                    .is_some_and(|elapsed| elapsed < GYRO_ONLY_LIMIT_US)
                    && e.charged_udeg < GYRO_ONLY_ERROR_LIMIT_UDEG
            });
        ControlEstimate {
            state: self.state,
            fault: self.fault,
            sample_time: time,
            up_q30: a.map(|v| v.up.q30()),
            upright_hemisphere: a.map(|v| v.up.upright_hemisphere()),
            pitch_and_rate: a.map(|v| v.up.pitch_and_rate(v.gyro)),
            reference_ready,
            gyro_only_budget_available,
        }
    }

    /// Full diagnostic snapshot, including calibration and counters. For
    /// the real-time control cycle use control_estimate() instead. Both
    /// methods project the current accepted state, never a cached angle.
    pub fn snapshot(&self) -> AttitudeSnapshot {
        let a = self.accepted.as_ref();
        let time = a.map(|v| v.time);
        let elapsed = |start: Option<SampleTime>| {
            time.zip(start)
                .and_then(|(t, s)| t.elapsed_since(s))
                .unwrap_or(0)
        };
        let episode_elapsed = self.episode.map(|e| elapsed(Some(e.origin)));
        let remaining = episode_elapsed.map(|t| GYRO_ONLY_LIMIT_US.saturating_sub(t));
        let charged = self
            .episode
            .zip(self.config.qualified_gyro_bounds)
            .map(|(e, _)| e.charged_udeg);
        let ready_duration = elapsed(self.ready_since);
        AttitudeSnapshot {
            state: self.state,
            fault: self.fault,
            sample_time: time,
            up_q30: a.map(|v| v.up.q30()),
            upright_hemisphere: a.map(|v| v.up.upright_hemisphere()),
            pitch_and_rate: a.map(|v| v.up.pitch_and_rate(v.gyro)),
            corrected_gyro_mdeg_s: a.map(|v| v.gyro.mdeg_s()),
            raw_score_q16: a.map_or(0, |v| v.raw),
            effective_score_q16: a.map_or(0, |v| v.effective),
            reference: a.map(|v| v.reference),
            hint_status: a.and_then(|v| v.hint),
            recovery_confirmation_us: elapsed(self.confirmation).min(RECOVERY_CONFIRM_US),
            recovery_ramp_us: elapsed(self.ramp).min(RECOVERY_RAMP_US),
            ready_duration_us: ready_duration,
            reference_ready: self.state == EstimatorState::Valid
                && ready_duration >= REFERENCE_READY_US,
            gyro_only_elapsed_us: episode_elapsed,
            gyro_only_remaining_us: remaining,
            gyro_only_error_udeg: charged,
            gyro_only_budget_available: self.state == EstimatorState::GyroOnly
                && remaining.is_some_and(|t| t > 0)
                && charged.is_some_and(|e| e < GYRO_ONLY_ERROR_LIMIT_UDEG),
            calibration: self.calibration,
        }
    }
}

fn available<T>(value: Corrected<T>) -> Result<T, Unavailable> {
    match value {
        Corrected::Available(v) => Ok(v),
        Corrected::Missing => Err(Unavailable::Missing),
        Corrected::Saturated => Err(Unavailable::Saturated),
        Corrected::Invalid => Err(Unavailable::Invalid),
        Corrected::OutOfCorrectedDomain => Err(Unavailable::OutOfCorrectedDomain),
    }
}
fn squared_i32(v: [i32; 3]) -> u64 {
    v.iter()
        .map(|&x| (i64::from(x) * i64::from(x)) as u64)
        .sum()
}
fn nearest_i64(n: i64, d: u64) -> i64 {
    let v = ((n.unsigned_abs() + d / 2) / d) as i64;
    if n < 0 {
        -v
    } else {
        v
    }
}
