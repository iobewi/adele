//! ATT-03 initial gyro offset estimation during asserted physical immobility.
//!
//! The estimate is the rounded arithmetic mean of source (raw, sensor-frame)
//! gyro rates over a continuous window of at least 2 s of real elapsed time.
//! Only bounded accumulators, counters, extrema and timestamps are stored.

use crate::calibration::{div_round_half_away, Calibration, MAX_GYRO_OFFSET_MDEG_S};
use crate::{InertialSample, Measurement, SampleTime};

/// Minimum observed duration, from first to last accepted sample timestamp.
pub const MIN_OBSERVATION_US: u64 = 2_000_000;
/// One g, in micro-g.
pub const ONE_G_UG: i64 = 1_000_000;
/// Accepted deviation of the corrected accelerometer norm from 1 g.
pub const ACCEL_NORM_TOLERANCE_UG: i64 = 50_000;
/// Accepted corrected accelerometer peak-to-peak range per axis.
pub const ACCEL_RANGE_LIMIT_UG: i32 = 30_000;
/// Accepted scale-adjusted, offset-uncorrected gyro vector norm.
pub const GYRO_NORM_LIMIT_MDEG_S: i64 = 20_000;
/// Accepted source gyro peak-to-peak range per axis.
pub const GYRO_RANGE_LIMIT_MDEG_S: i32 = 1_000;
/// Hard cap on accepted samples (2 s inclusive at the 500 us minimum interval).
pub const MAX_CALIBRATION_SAMPLES: u32 = 4_001;
/// Hard arithmetic interval domain admitted by ATT-01-R1, in microseconds.
pub const MIN_INTERVAL_DOMAIN_US: u32 = 500;
/// Hard arithmetic interval domain admitted by ATT-01-R1, in microseconds.
pub const MAX_INTERVAL_DOMAIN_US: u32 = 10_000;

/// Caller's explicit assertion that the system is physically immobilized.
///
/// A precondition supplied by the caller, never inferred or proven by the
/// estimator: low measured rates do not demonstrate immobility.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ImmobilizationAssertion(());

impl ImmobilizationAssertion {
    /// The caller asserts that the fixture physically prevents motion.
    pub const fn caller_asserts_physical_immobilization() -> Self {
        Self(())
    }
}

/// Per-sample continuation of the immobilization assertion.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Immobility {
    Maintained,
    Interrupted,
}

/// Accepted interval between consecutive samples, inclusive, within the hard
/// domain [500, 10,000] us. There is no gap bridging during calibration.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CalibrationTiming {
    min_interval_us: u32,
    max_interval_us: u32,
}

/// Invalid calibration timing configuration.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct InvalidTiming;

impl CalibrationTiming {
    /// The ATT-01-R1 reference normal interval range, [1,000, 5,000] us.
    pub const REFERENCE: Self = Self {
        min_interval_us: 1_000,
        max_interval_us: 5_000,
    };

    pub fn new(min_interval_us: u32, max_interval_us: u32) -> Result<Self, InvalidTiming> {
        if min_interval_us < MIN_INTERVAL_DOMAIN_US
            || max_interval_us > MAX_INTERVAL_DOMAIN_US
            || min_interval_us > max_interval_us
        {
            return Err(InvalidTiming);
        }
        Ok(Self {
            min_interval_us,
            max_interval_us,
        })
    }

    pub const fn min_interval_us(self) -> u32 {
        self.min_interval_us
    }

    pub const fn max_interval_us(self) -> u32 {
        self.max_interval_us
    }
}

/// Unavailable source measurement status.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Unavailable {
    Missing,
    Saturated,
    Invalid,
    OutOfCorrectedDomain,
}

/// Reason a calibration window was rejected. A rejected window does not
/// install estimated offsets; explicit replacement installs the supplied parameters.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GyroBiasRejection {
    ImmobilizationInterrupted,
    TimeRegression,
    RepeatedTimestamp,
    IntervalOutOfRange { interval_us: u64 },
    GyroUnavailable(Unavailable),
    AccelUnavailable(Unavailable),
    AccelNormOutOfTolerance,
    AccelRangeExceeded,
    GyroNormExceeded,
    GyroRangeExceeded,
    OffsetOutOfRange,
    SampleLimitExceeded,
    CalibrationReplaced,
    Aborted,
}

/// Calibration session state.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GyroBiasState {
    /// No session has been started.
    Idle,
    /// Accumulating a continuous window; parameters are not yet changed.
    Collecting,
    /// The estimated offsets replaced the gyro offsets; scales are unchanged.
    Accepted,
    /// The window was rejected; no estimated offsets were installed.
    /// CalibrationReplaced indicates an explicit installation of known parameters.
    Rejected(GyroBiasRejection),
}

/// Non-blocking diagnostic view of the calibrator. Extrema cover accepted
/// samples only: source gyro (sensor frame) and corrected accelerometer.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct GyroBiasReport {
    pub state: GyroBiasState,
    pub timing: CalibrationTiming,
    pub accepted_samples: u32,
    pub observed_duration_us: u64,
    pub first_sample: Option<SampleTime>,
    pub last_sample: Option<SampleTime>,
    pub gyro_min_mdeg_s: Option<[i32; 3]>,
    pub gyro_max_mdeg_s: Option<[i32; 3]>,
    pub accel_min_ug: Option<[i32; 3]>,
    pub accel_max_ug: Option<[i32; 3]>,
    /// Rounded mean of source gyro rates, set only when accepted.
    pub estimated_offsets_mdeg_s: Option<[i32; 3]>,
    /// The calibration currently applied by `Calibrator::correct`.
    pub calibration: Calibration,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Window {
    first: SampleTime,
    last: SampleTime,
    count: u32,
    sum: [i64; 3],
    gyro_min: [i32; 3],
    gyro_max: [i32; 3],
    accel_min: [i32; 3],
    accel_max: [i32; 3],
}

/// Applies known calibration and estimates initial gyro offsets.
///
/// Every operation is constant-time. A rejected window never modifies the
/// accepted calibration; an accepted window replaces only the gyro offsets.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Calibrator {
    calibration: Calibration,
    state: GyroBiasState,
    timing: CalibrationTiming,
    window: Option<Window>,
    estimate: Option<[i32; 3]>,
}

fn spread_ok(min: [i32; 3], max: [i32; 3], limit: i32) -> bool {
    (0..3).all(|axis| i64::from(max[axis]) - i64::from(min[axis]) <= i64::from(limit))
}

impl Calibrator {
    pub const fn new(calibration: Calibration) -> Self {
        Self {
            calibration,
            state: GyroBiasState::Idle,
            timing: CalibrationTiming::REFERENCE,
            window: None,
            estimate: None,
        }
    }

    /// The calibration currently applied.
    pub const fn calibration(&self) -> Calibration {
        self.calibration
    }

    pub const fn state(&self) -> GyroBiasState {
        self.state
    }

    /// Install validated known parameters and discard earlier session evidence.
    ///
    /// An ongoing window is rejected: its consistency checks used the old
    /// parameters. In every other state, return to Idle. This also applies
    /// when the supplied parameters equal the current ones. No previous
    /// estimate, timestamps or extrema describe the replacement calibration.
    /// The timing configuration is retained until the next explicit session.
    pub fn replace_calibration(&mut self, calibration: Calibration) {
        self.state = if self.state == GyroBiasState::Collecting {
            GyroBiasState::Rejected(GyroBiasRejection::CalibrationReplaced)
        } else {
            GyroBiasState::Idle
        };
        self.calibration = calibration;
        self.window = None;
        self.estimate = None;
    }

    /// Correct a sample with the current calibration (sensor frame).
    pub fn correct(&self, sample: &InertialSample) -> crate::CorrectedSensorSample {
        self.calibration.correct(sample)
    }

    /// Start a new window, discarding any previous window and estimate.
    pub fn begin_gyro_bias(
        &mut self,
        _assertion: ImmobilizationAssertion,
        timing: CalibrationTiming,
    ) {
        self.state = GyroBiasState::Collecting;
        self.timing = timing;
        self.window = None;
        self.estimate = None;
    }

    /// Abort an ongoing window; the current calibration is unchanged.
    pub fn abort(&mut self) {
        if self.state == GyroBiasState::Collecting {
            self.state = GyroBiasState::Rejected(GyroBiasRejection::Aborted);
        }
    }

    /// Offer one sample. Ignored unless collecting. The window is accepted on
    /// the first sample whose timestamp is at least 2 s after the first one.
    pub fn observe(&mut self, sample: &InertialSample, immobility: Immobility) -> GyroBiasState {
        if self.state != GyroBiasState::Collecting {
            return self.state;
        }
        match self.evaluate(sample, immobility) {
            Ok(window) => {
                self.window = Some(window);
                if window.last.us() - window.first.us() >= MIN_OBSERVATION_US {
                    self.finish(window);
                }
            }
            Err(reason) => self.state = GyroBiasState::Rejected(reason),
        }
        self.state
    }

    fn evaluate(
        &self,
        sample: &InertialSample,
        immobility: Immobility,
    ) -> Result<Window, GyroBiasRejection> {
        use GyroBiasRejection as R;
        if immobility != Immobility::Maintained {
            return Err(R::ImmobilizationInterrupted);
        }
        if let Some(window) = self.window {
            let interval = sample
                .sample_time
                .elapsed_since(window.last)
                .ok_or(R::TimeRegression)?;
            if interval == 0 {
                return Err(R::RepeatedTimestamp);
            }
            if interval < u64::from(self.timing.min_interval_us)
                || interval > u64::from(self.timing.max_interval_us)
            {
                return Err(R::IntervalOutOfRange {
                    interval_us: interval,
                });
            }
        }
        let gyro = match sample.angular_velocity {
            Measurement::Available(value) => value,
            Measurement::Missing => return Err(R::GyroUnavailable(Unavailable::Missing)),
            Measurement::Saturated => return Err(R::GyroUnavailable(Unavailable::Saturated)),
            Measurement::Invalid => return Err(R::GyroUnavailable(Unavailable::Invalid)),
        };
        let accel = match sample.specific_force {
            Measurement::Available(value) => self
                .calibration
                .accel()
                .correct(value)
                .ok_or(R::AccelUnavailable(Unavailable::OutOfCorrectedDomain))?,
            Measurement::Missing => return Err(R::AccelUnavailable(Unavailable::Missing)),
            Measurement::Saturated => return Err(R::AccelUnavailable(Unavailable::Saturated)),
            Measurement::Invalid => return Err(R::AccelUnavailable(Unavailable::Invalid)),
        };

        // Corrected accelerometer norm, compared exactly through squares
        // (each axis <= 2e7 ug, sum < 1.2e15).
        let accel_ug = accel.ug();
        let accel_squared: i64 = accel_ug.iter().map(|&v| i64::from(v) * i64::from(v)).sum();
        let low = ONE_G_UG - ACCEL_NORM_TOLERANCE_UG;
        let high = ONE_G_UG + ACCEL_NORM_TOLERANCE_UG;
        if accel_squared < low * low || accel_squared > high * high {
            return Err(R::AccelNormOutOfTolerance);
        }

        // Scale-adjusted gyro norm before offset correction (vector, not axes).
        let adjusted = self.calibration.gyro().scale_only(gyro);
        let gyro_squared: i64 = adjusted.iter().map(|v| v * v).sum();
        if gyro_squared > GYRO_NORM_LIMIT_MDEG_S * GYRO_NORM_LIMIT_MDEG_S {
            return Err(R::GyroNormExceeded);
        }

        let raw = gyro.mdeg_s();
        let mut next = match self.window {
            None => Window {
                first: sample.sample_time,
                last: sample.sample_time,
                count: 0,
                sum: [0; 3],
                gyro_min: raw,
                gyro_max: raw,
                accel_min: accel_ug,
                accel_max: accel_ug,
            },
            Some(window) => window,
        };
        if next.count >= MAX_CALIBRATION_SAMPLES {
            return Err(R::SampleLimitExceeded);
        }
        for axis in 0..3 {
            next.gyro_min[axis] = next.gyro_min[axis].min(raw[axis]);
            next.gyro_max[axis] = next.gyro_max[axis].max(raw[axis]);
            next.accel_min[axis] = next.accel_min[axis].min(accel_ug[axis]);
            next.accel_max[axis] = next.accel_max[axis].max(accel_ug[axis]);
            // <= 4,001 * 2,000,000 < 8.1e9 in magnitude.
            next.sum[axis] += i64::from(raw[axis]);
        }
        if !spread_ok(next.accel_min, next.accel_max, ACCEL_RANGE_LIMIT_UG) {
            return Err(R::AccelRangeExceeded);
        }
        if !spread_ok(next.gyro_min, next.gyro_max, GYRO_RANGE_LIMIT_MDEG_S) {
            return Err(R::GyroRangeExceeded);
        }
        next.count += 1;
        next.last = sample.sample_time;
        Ok(next)
    }

    fn finish(&mut self, window: Window) {
        let count = i64::from(window.count);
        let mean = window.sum.map(|sum| div_round_half_away(sum, count));
        let limit = i64::from(MAX_GYRO_OFFSET_MDEG_S);
        if mean.iter().any(|value| !(-limit..=limit).contains(value)) {
            self.state = GyroBiasState::Rejected(GyroBiasRejection::OffsetOutOfRange);
            return;
        }
        // Within +/-20,000: fits i32 and the gyro offset domain.
        let offsets = mean.map(|value| value as i32);
        match self.calibration.gyro().with_offsets_mdeg_s(offsets) {
            Ok(gyro) => {
                self.calibration = self.calibration.with_gyro(gyro);
                self.estimate = Some(offsets);
                self.state = GyroBiasState::Accepted;
            }
            Err(_) => {
                self.state = GyroBiasState::Rejected(GyroBiasRejection::OffsetOutOfRange);
            }
        }
    }

    /// Diagnostic snapshot without allocation.
    pub fn report(&self) -> GyroBiasReport {
        let window = self.window;
        GyroBiasReport {
            state: self.state,
            timing: self.timing,
            accepted_samples: window.map_or(0, |w| w.count),
            observed_duration_us: window.map_or(0, |w| w.last.us() - w.first.us()),
            first_sample: window.map(|w| w.first),
            last_sample: window.map(|w| w.last),
            gyro_min_mdeg_s: window.map(|w| w.gyro_min),
            gyro_max_mdeg_s: window.map(|w| w.gyro_max),
            accel_min_ug: window.map(|w| w.accel_min),
            accel_max_ug: window.map(|w| w.accel_max),
            estimated_offsets_mdeg_s: self.estimate,
            calibration: self.calibration,
        }
    }
}
