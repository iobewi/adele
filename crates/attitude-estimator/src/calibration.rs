//! ATT-03 known sensor-axis calibration: offsets and diagonal scale factors.
//!
//! Calibration is applied per sensor axis, in the sensor frame, before the
//! ATT-02 mounting transform. Parameters are validated value types whose
//! fields cannot be modified without validation.

use crate::{
    AccelerationAid, AngularVelocity, InertialSample, Measurement, Mounting, SampleTime,
    SpecificForce,
};

/// Nominal (unit) scale factor, in parts per million.
pub const NOMINAL_SCALE_PPM: i32 = 1_000_000;
/// Smallest accepted scale factor, in parts per million (inclusive).
pub const MIN_SCALE_PPM: i32 = 900_000;
/// Largest accepted scale factor, in parts per million (inclusive).
pub const MAX_SCALE_PPM: i32 = 1_100_000;
/// Largest accepted accelerometer offset magnitude per axis, in micro-g.
pub const MAX_ACCEL_OFFSET_UG: i32 = 500_000;
/// Largest accepted gyro offset magnitude per axis, in millidegrees/s.
pub const MAX_GYRO_OFFSET_MDEG_S: i32 = 20_000;
/// Largest accepted corrected specific-force magnitude per axis, in micro-g.
///
/// Distinct from the ATT-02 source limit and from any later reference
/// confidence condition. With the accepted source, offset and scale domains
/// the corrected magnitude cannot exceed 18,150,000 ug; the check remains.
pub const MAX_CORRECTED_SPECIFIC_FORCE_UG: i32 = 20_000_000;
/// Largest accepted corrected angular-velocity vector norm, in millidegrees/s.
pub const MAX_CORRECTED_ANGULAR_RATE_NORM_MDEG_S: i32 = 2_000_000;

const PPM_DENOMINATOR: i64 = 1_000_000;

/// Rejected calibration parameter. The previous parameters remain unchanged.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CalibrationError {
    AccelOffsetOutOfRange,
    GyroOffsetOutOfRange,
    ScaleOutOfRange,
}

/// Signed division rounded to nearest, ties away from zero. `denominator > 0`.
pub(crate) const fn div_round_half_away(numerator: i64, denominator: i64) -> i64 {
    let quotient = numerator / denominator;
    let remainder = numerator % denominator;
    // |remainder| < denominator, so doubling cannot overflow for our domains.
    if remainder.unsigned_abs() * 2 >= denominator.unsigned_abs() {
        if numerator < 0 {
            quotient - 1
        } else {
            quotient + 1
        }
    } else {
        quotient
    }
}

/// round((raw - offset) * scale / 1,000,000), widened before subtraction.
/// Bounded by 16.5e6 * 1.1e6 < 1.82e13 for validated inputs.
const fn correct_axis(raw: i32, offset: i32, scale_ppm: i32) -> i64 {
    let shifted = raw as i64 - offset as i64;
    div_round_half_away(shifted * scale_ppm as i64, PPM_DENOMINATOR)
}

fn validate_scales(scales_ppm: [i32; 3]) -> Result<[i32; 3], CalibrationError> {
    if scales_ppm
        .iter()
        .all(|scale| (MIN_SCALE_PPM..=MAX_SCALE_PPM).contains(scale))
    {
        Ok(scales_ppm)
    } else {
        Err(CalibrationError::ScaleOutOfRange)
    }
}

fn within(values: [i32; 3], limit: i32) -> bool {
    values.iter().all(|value| (-limit..=limit).contains(value))
}

/// Known accelerometer calibration in sensor axes: offsets (ug) and scales (ppm).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AccelCalibration {
    offsets_ug: [i32; 3],
    scales_ppm: [i32; 3],
}

impl AccelCalibration {
    /// Zero offsets and unit scales: corrected values equal source values.
    pub const IDENTITY: Self = Self {
        offsets_ug: [0; 3],
        scales_ppm: [NOMINAL_SCALE_PPM; 3],
    };

    pub fn new(offsets_ug: [i32; 3], scales_ppm: [i32; 3]) -> Result<Self, CalibrationError> {
        let scales_ppm = validate_scales(scales_ppm)?;
        if !within(offsets_ug, MAX_ACCEL_OFFSET_UG) {
            return Err(CalibrationError::AccelOffsetOutOfRange);
        }
        Ok(Self {
            offsets_ug,
            scales_ppm,
        })
    }

    pub const fn offsets_ug(self) -> [i32; 3] {
        self.offsets_ug
    }

    pub const fn scales_ppm(self) -> [i32; 3] {
        self.scales_ppm
    }

    /// Validated copy with new offsets and unchanged scales.
    pub fn with_offsets_ug(self, offsets_ug: [i32; 3]) -> Result<Self, CalibrationError> {
        Self::new(offsets_ug, self.scales_ppm)
    }

    /// Validated copy with new scales and unchanged offsets.
    pub fn with_scales_ppm(self, scales_ppm: [i32; 3]) -> Result<Self, CalibrationError> {
        Self::new(self.offsets_ug, scales_ppm)
    }

    /// Correct each sensor axis; None if any corrected axis exceeds its domain.
    pub fn correct(self, source: SpecificForce) -> Option<CorrectedSpecificForce> {
        let raw = source.ug();
        let mut corrected = [0_i32; 3];
        for axis in 0..3 {
            let value = correct_axis(raw[axis], self.offsets_ug[axis], self.scales_ppm[axis]);
            if value.unsigned_abs() > MAX_CORRECTED_SPECIFIC_FORCE_UG as u64 {
                return None;
            }
            // Checked above: |value| <= 20,000,000 fits i32.
            corrected[axis] = value as i32;
        }
        Some(CorrectedSpecificForce(corrected))
    }
}

/// Known gyro calibration in sensor axes: offsets (mdeg/s) and scales (ppm).
///
/// Offsets are expressed in source (uncorrected) units and subtracted before
/// scaling, so an offset estimated as the mean of source rates is directly usable.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct GyroCalibration {
    offsets_mdeg_s: [i32; 3],
    scales_ppm: [i32; 3],
}

impl GyroCalibration {
    /// Zero offsets and unit scales: corrected values equal source values.
    pub const IDENTITY: Self = Self {
        offsets_mdeg_s: [0; 3],
        scales_ppm: [NOMINAL_SCALE_PPM; 3],
    };

    pub fn new(offsets_mdeg_s: [i32; 3], scales_ppm: [i32; 3]) -> Result<Self, CalibrationError> {
        let scales_ppm = validate_scales(scales_ppm)?;
        if !within(offsets_mdeg_s, MAX_GYRO_OFFSET_MDEG_S) {
            return Err(CalibrationError::GyroOffsetOutOfRange);
        }
        Ok(Self {
            offsets_mdeg_s,
            scales_ppm,
        })
    }

    pub const fn offsets_mdeg_s(self) -> [i32; 3] {
        self.offsets_mdeg_s
    }

    pub const fn scales_ppm(self) -> [i32; 3] {
        self.scales_ppm
    }

    /// Validated copy with new offsets and unchanged scales.
    pub fn with_offsets_mdeg_s(self, offsets_mdeg_s: [i32; 3]) -> Result<Self, CalibrationError> {
        Self::new(offsets_mdeg_s, self.scales_ppm)
    }

    /// Validated copy with new scales and unchanged offsets.
    pub fn with_scales_ppm(self, scales_ppm: [i32; 3]) -> Result<Self, CalibrationError> {
        Self::new(self.offsets_mdeg_s, scales_ppm)
    }

    /// Correct each sensor axis; None if the corrected vector norm exceeds
    /// 2,000,000 mdeg/s. The norm is compared exactly through squares.
    pub fn correct(self, source: AngularVelocity) -> Option<CorrectedAngularVelocity> {
        let raw = source.mdeg_s();
        let mut corrected = [0_i64; 3];
        for (axis, value) in corrected.iter_mut().enumerate() {
            *value = correct_axis(raw[axis], self.offsets_mdeg_s[axis], self.scales_ppm[axis]);
        }
        // Each |value| <= 2.222e6, so the square sum is < 1.5e13.
        let norm_squared: i64 = corrected.iter().map(|value| value * value).sum();
        let limit = MAX_CORRECTED_ANGULAR_RATE_NORM_MDEG_S as i64;
        if norm_squared > limit * limit {
            return None;
        }
        // Norm bound implies every |value| <= 2,000,000.
        Some(CorrectedAngularVelocity(
            corrected.map(|value| value as i32),
        ))
    }

    /// Scale-adjusted source rate, round(raw * scale / 1e6), without offset.
    pub(crate) fn scale_only(self, source: AngularVelocity) -> [i64; 3] {
        let raw = source.mdeg_s();
        let mut adjusted = [0_i64; 3];
        for (axis, value) in adjusted.iter_mut().enumerate() {
            *value = correct_axis(raw[axis], 0, self.scales_ppm[axis]);
        }
        adjusted
    }
}

/// Complete validated calibration for both inertial sensors.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Calibration {
    accel: AccelCalibration,
    gyro: GyroCalibration,
}

impl Calibration {
    /// Identity calibration for both sensors.
    pub const IDENTITY: Self = Self {
        accel: AccelCalibration::IDENTITY,
        gyro: GyroCalibration::IDENTITY,
    };

    /// Combine already validated parts.
    pub const fn new(accel: AccelCalibration, gyro: GyroCalibration) -> Self {
        Self { accel, gyro }
    }

    pub const fn accel(self) -> AccelCalibration {
        self.accel
    }

    pub const fn gyro(self) -> GyroCalibration {
        self.gyro
    }

    pub const fn with_accel(self, accel: AccelCalibration) -> Self {
        Self { accel, ..self }
    }

    pub const fn with_gyro(self, gyro: GyroCalibration) -> Self {
        Self { gyro, ..self }
    }

    /// Correct a sensor-frame sample. Unavailable statuses are propagated;
    /// no numeric value is substituted for a missing, saturated or invalid input.
    pub fn correct(self, sample: &InertialSample) -> CorrectedSensorSample {
        CorrectedSensorSample {
            sample_time: sample.sample_time,
            specific_force: Corrected::from_measurement(sample.specific_force, |value| {
                self.accel.correct(value)
            }),
            angular_velocity: Corrected::from_measurement(sample.angular_velocity, |value| {
                self.gyro.correct(value)
            }),
            acceleration_aid: sample.acceleration_aid,
        }
    }

    /// Calibrate in the sensor frame, then apply the mounting transform.
    pub fn correct_and_mount(self, sample: &InertialSample, mounting: Mounting) -> BodySample {
        self.correct(sample).to_body(mounting)
    }
}

/// Result of correcting one measurement.
///
/// Source statuses are propagated unchanged. `OutOfCorrectedDomain` reports an
/// available source whose corrected value lies outside the corrected domain.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Corrected<T> {
    Available(T),
    Missing,
    Saturated,
    Invalid,
    OutOfCorrectedDomain,
}

impl<T> Corrected<T> {
    fn from_measurement<S>(source: Measurement<S>, correct: impl FnOnce(S) -> Option<T>) -> Self {
        match source {
            Measurement::Available(value) => match correct(value) {
                Some(corrected) => Self::Available(corrected),
                None => Self::OutOfCorrectedDomain,
            },
            Measurement::Missing => Self::Missing,
            Measurement::Saturated => Self::Saturated,
            Measurement::Invalid => Self::Invalid,
        }
    }

    /// The corrected value, or None for every unavailable status.
    pub fn available(self) -> Option<T> {
        match self {
            Self::Available(value) => Some(value),
            _ => None,
        }
    }

    fn map<U>(self, f: impl FnOnce(T) -> Option<U>) -> Corrected<U> {
        match self {
            Self::Available(value) => match f(value) {
                Some(mapped) => Corrected::Available(mapped),
                None => Corrected::OutOfCorrectedDomain,
            },
            Self::Missing => Corrected::Missing,
            Self::Saturated => Corrected::Saturated,
            Self::Invalid => Corrected::Invalid,
            Self::OutOfCorrectedDomain => Corrected::OutOfCorrectedDomain,
        }
    }
}

/// Calibrated specific force, still in the sensor frame (micro-g).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CorrectedSpecificForce([i32; 3]);

impl CorrectedSpecificForce {
    pub const fn ug(self) -> [i32; 3] {
        self.0
    }

    /// Apply the mounting after calibration.
    pub fn to_body(self, mounting: Mounting) -> Option<BodySpecificForce> {
        mounting.sensor_to_body(self.0).ok().map(BodySpecificForce)
    }
}

/// Calibrated angular velocity, still in the sensor frame (millidegrees/s).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CorrectedAngularVelocity([i32; 3]);

impl CorrectedAngularVelocity {
    pub const fn mdeg_s(self) -> [i32; 3] {
        self.0
    }

    /// Apply the mounting after calibration.
    pub fn to_body(self, mounting: Mounting) -> Option<BodyAngularVelocity> {
        mounting
            .sensor_to_body(self.0)
            .ok()
            .map(BodyAngularVelocity)
    }
}

/// Calibrated specific force in body coordinates (micro-g).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BodySpecificForce([i32; 3]);

impl BodySpecificForce {
    pub const fn ug(self) -> [i32; 3] {
        self.0
    }
}

/// Calibrated angular velocity in body coordinates (millidegrees/s).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BodyAngularVelocity([i32; 3]);

impl BodyAngularVelocity {
    pub const fn mdeg_s(self) -> [i32; 3] {
        self.0
    }
}

/// One calibrated sample in sensor axes. The acceleration aid is already a
/// body-frame quantity and is carried unchanged, never calibrated or remapped.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CorrectedSensorSample {
    pub sample_time: SampleTime,
    pub specific_force: Corrected<CorrectedSpecificForce>,
    pub angular_velocity: Corrected<CorrectedAngularVelocity>,
    pub acceleration_aid: AccelerationAid,
}

impl CorrectedSensorSample {
    /// Apply the mounting to both calibrated sensors.
    pub fn to_body(self, mounting: Mounting) -> BodySample {
        BodySample {
            sample_time: self.sample_time,
            specific_force: self.specific_force.map(|value| value.to_body(mounting)),
            angular_velocity: self.angular_velocity.map(|value| value.to_body(mounting)),
            acceleration_aid: self.acceleration_aid,
        }
    }
}

/// One calibrated sample in body coordinates, available to later stages.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BodySample {
    pub sample_time: SampleTime,
    pub specific_force: Corrected<BodySpecificForce>,
    pub angular_velocity: Corrected<BodyAngularVelocity>,
    pub acceleration_aid: AccelerationAid,
}
