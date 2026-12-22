#![no_std]
#![forbid(unsafe_code)]

//! Integer inertial measurement, frame and calibration contracts.
//!
//! ATT-02 provides representation and mounting. ATT-03 adds known sensor-axis
//! calibration and initial gyro offset estimation under asserted immobility.
//! ATT-04 adds an accelerometer-only apparent gravity direction and pitch.
//! ATT-05 adds pure gyroscope prediction; ATT-06 adds reference scoring and
//! pure complementary fusion. ATT-07 adds the stateful estimator lifecycle.
//! No motor control or controller arming authority.
//! See the crate README for conventions.

#![doc = include_str!("../README.md")]

mod accel_reference;
mod calibration;
mod estimator;
mod fusion;
mod gyro_bias;
mod integer_math;
mod prediction;

pub use accel_reference::{
    AccelReference, AccelReferenceError, PitchError, UpDirection, FULL_NORM_ERROR_UG,
    MIN_REFERENCE_NORM_UG, NORM_SCORE_FULL_Q16, ZERO_NORM_ERROR_UG,
};
pub use calibration::{
    AccelCalibration, BodyAngularVelocity, BodySample, BodySpecificForce, Calibration,
    CalibrationError, Corrected, CorrectedAngularVelocity, CorrectedSensorSample,
    CorrectedSpecificForce, GyroCalibration, MAX_ACCEL_OFFSET_UG,
    MAX_CORRECTED_ANGULAR_RATE_NORM_MDEG_S, MAX_CORRECTED_SPECIFIC_FORCE_UG,
    MAX_GYRO_OFFSET_MDEG_S, MAX_SCALE_PPM, MIN_SCALE_PPM, NOMINAL_SCALE_PPM,
};
pub use gyro_bias::{
    CalibrationTiming, Calibrator, GyroBiasRejection, GyroBiasReport, GyroBiasState, Immobility,
    ImmobilizationAssertion, InvalidTiming, Unavailable, ACCEL_NORM_TOLERANCE_UG,
    ACCEL_RANGE_LIMIT_UG, GYRO_NORM_LIMIT_MDEG_S, GYRO_RANGE_LIMIT_MDEG_S, MAX_CALIBRATION_SAMPLES,
    MAX_INTERVAL_DOMAIN_US, MIN_INTERVAL_DOMAIN_US, MIN_OBSERVATION_US, ONE_G_UG,
};

pub use estimator::{
    AttitudeEstimator, AttitudeSnapshot, ControlEstimate, DroppedSample, EstimatorConfig,
    EstimatorConfigError, EstimatorFault, EstimatorState, EstimatorTiming, EstimatorUpdate,
    InitializationRejection, QualifiedGyroBounds, ReferenceStatus, GYRO_ONLY_ERROR_LIMIT_UDEG,
    GYRO_ONLY_LIMIT_US, INITIALIZATION_MAX_SAMPLES, INITIALIZATION_US,
    NUMERICAL_STEP_ALLOWANCE_UDEG, RECOVERY_CONFIRM_US, RECOVERY_RAMP_US, REFERENCE_READY_US,
};
pub use fusion::{
    FusionAssessment, FusionConfig, FusionError, FusionUpdate, HintPolicy, HintRejection,
    HintStatus, DEFAULT_FUSION_TAU_US, FULL_INNOVATION_Q40, MAX_FUSION_TAU_US,
    MAX_HINT_UNCERTAINTY_UG, MIN_FUSION_TAU_US, MIN_REFERENCE_SCORE_Q16, ZERO_INNOVATION_Q40,
};
pub use prediction::PredictionError;

/// Maximum magnitude of each source specific-force component, in micro-g.
pub const MAX_SPECIFIC_FORCE_UG: i32 = 16_000_000;
/// Maximum magnitude of each source angular-rate component, in millidegrees/s.
pub const MAX_ANGULAR_RATE_MDEG_S: i32 = 2_000_000;
/// Maximum magnitude of each acceleration-hint component, in micro-g.
pub const MAX_HINT_ACCELERATION_UG: i32 = 20_000_000;
/// Maximum magnitude of each lever-arm component, in micrometres.
pub const MAX_LEVER_ARM_UM: i32 = 2_000_000;

/// Invalid representation, not an estimator or controller fault.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RepresentationError {
    ComponentOutOfRange,
    InvalidAxis,
    DuplicateAxis,
    ReflectedFrame,
    ArithmeticOverflow,
}

fn validate_components(components: [i32; 3], limit: i32) -> Result<[i32; 3], RepresentationError> {
    if components
        .iter()
        .any(|value| !(-limit..=limit).contains(value))
    {
        return Err(RepresentationError::ComponentOutOfRange);
    }
    Ok(components)
}

/// Sensor specific force, in micro-g, before estimator calibration.
///
/// A per-axis representation limit, not a sensor saturation threshold.
/// Zero and high norms are representable; reference validity is a later stage.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SpecificForce([i32; 3]);

impl SpecificForce {
    pub fn from_ug(components: [i32; 3]) -> Result<Self, RepresentationError> {
        validate_components(components, MAX_SPECIFIC_FORCE_UG).map(Self)
    }

    pub const fn ug(self) -> [i32; 3] {
        self.0
    }
}

/// Sensor angular velocity, in millidegrees/s, before calibration.
///
/// The per-axis input range is not the eventual corrected vector-norm limit.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AngularVelocity([i32; 3]);

impl AngularVelocity {
    pub fn from_mdeg_s(components: [i32; 3]) -> Result<Self, RepresentationError> {
        validate_components(components, MAX_ANGULAR_RATE_MDEG_S).map(Self)
    }

    pub const fn mdeg_s(self) -> [i32; 3] {
        self.0
    }
}

/// Absolute sample time on the caller's monotonic microsecond clock.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub struct SampleTime(u64);

impl SampleTime {
    pub const fn from_us(us: u64) -> Self {
        Self(us)
    }

    pub const fn us(self) -> u64 {
        self.0
    }

    /// Checked difference. Equal timestamps yield zero; regression yields None.
    /// No freshness or interval policy is imposed at this representation layer.
    pub const fn elapsed_since(self, previous: Self) -> Option<u64> {
        self.0.checked_sub(previous.0)
    }
}

/// Acquisition status; unavailable samples cannot carry stale numeric values.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Measurement<T> {
    Available(T),
    Missing,
    Saturated,
    Invalid,
}

/// Physical provenance of an optional acceleration estimate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AccelerationSource {
    CommandModel,
    IndependentlyObserved,
}

/// Acceleration at the IMU point, expressed in the body frame (micro-g).
///
/// Does not include gravity. The uncertainty is the caller's declared
/// conservative total vector error bound, not a verified confidence estimate.
/// Construction does not authorize the hint for fusion.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AccelerationHint {
    acceleration_ug: [i32; 3],
    sample_time: SampleTime,
    source: AccelerationSource,
    uncertainty_ug: u32,
}

impl AccelerationHint {
    pub fn new(
        acceleration_ug: [i32; 3],
        sample_time: SampleTime,
        source: AccelerationSource,
        uncertainty_ug: u32,
    ) -> Result<Self, RepresentationError> {
        Ok(Self {
            acceleration_ug: validate_components(acceleration_ug, MAX_HINT_ACCELERATION_UG)?,
            sample_time,
            source,
            uncertainty_ug,
        })
    }

    pub const fn acceleration_ug(self) -> [i32; 3] {
        self.acceleration_ug
    }

    pub const fn sample_time(self) -> SampleTime {
        self.sample_time
    }

    pub const fn source(self) -> AccelerationSource {
        self.source
    }

    pub const fn uncertainty_ug(self) -> u32 {
        self.uncertainty_ug
    }
}

/// Optional caller-provided aid, independent of the sensor axes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AccelerationAid {
    Absent,
    Invalid(AccelerationSource),
    Available(AccelerationHint),
}

/// Structural hint rejection; later fusion also checks qualification and error.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HintError {
    DeclaredInvalid(AccelerationSource),
    TimestampMismatch,
}

/// One coherent acquisition in the sensor frame.
///
/// The caller is responsible for ensuring the axes correspond to sample_time.
/// The optional aid is already in the body frame and must not be remapped.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct InertialSample {
    pub sample_time: SampleTime,
    pub specific_force: Measurement<SpecificForce>,
    pub angular_velocity: Measurement<AngularVelocity>,
    pub acceleration_aid: AccelerationAid,
}

impl InertialSample {
    /// Structural check only: does not establish physical truth or authorize use.
    pub fn coherent_hint(&self) -> Result<Option<AccelerationHint>, HintError> {
        match self.acceleration_aid {
            AccelerationAid::Absent => Ok(None),
            AccelerationAid::Invalid(source) => Err(HintError::DeclaredInvalid(source)),
            AccelerationAid::Available(hint) => {
                if hint.sample_time() == self.sample_time {
                    Ok(Some(hint))
                } else {
                    Err(HintError::TimestampMismatch)
                }
            }
        }
    }
}

/// Body-frame displacement from the caller-defined reference point to the IMU.
///
/// Geometry is reserved for the caller's acceleration model, not applied
/// automatically to a hint that already describes the IMU point.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct LeverArm([i32; 3]);

impl LeverArm {
    pub fn from_um(components: [i32; 3]) -> Result<Self, RepresentationError> {
        validate_components(components, MAX_LEVER_ARM_UM).map(Self)
    }

    pub const fn um(self) -> [i32; 3] {
        self.0
    }
}

/// Signed source axis. A mounting's entries select the source for body X/Y/Z.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SignedAxis {
    PosX,
    NegX,
    PosY,
    NegY,
    PosZ,
    NegZ,
}

impl SignedAxis {
    /// Decode configuration notation: +/-1=X, +/-2=Y, +/-3=Z.
    pub const fn from_signed_index(axis: i8) -> Result<Self, RepresentationError> {
        match axis {
            1 => Ok(Self::PosX),
            -1 => Ok(Self::NegX),
            2 => Ok(Self::PosY),
            -2 => Ok(Self::NegY),
            3 => Ok(Self::PosZ),
            -3 => Ok(Self::NegZ),
            _ => Err(RepresentationError::InvalidAxis),
        }
    }

    const fn index(self) -> usize {
        match self {
            Self::PosX | Self::NegX => 0,
            Self::PosY | Self::NegY => 1,
            Self::PosZ | Self::NegZ => 2,
        }
    }

    const fn negative(self) -> bool {
        matches!(self, Self::NegX | Self::NegY | Self::NegZ)
    }
}

/// A proper orthogonal sensor-to-body mounting (determinant +1).
///
/// Body X forward, Y left, Z up at nominal upright. Each output axis selects
/// one signed input axis. Calibration must precede this transform.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Mounting([SignedAxis; 3]);

impl Mounting {
    pub const IDENTITY: Self = Self([SignedAxis::PosX, SignedAxis::PosY, SignedAxis::PosZ]);

    pub fn new(axes: [SignedAxis; 3]) -> Result<Self, RepresentationError> {
        let [a, b, c] = axes.map(SignedAxis::index);
        if a == b || b == c || a == c {
            return Err(RepresentationError::DuplicateAxis);
        }
        let odd_permutation = (a > b) ^ (a > c) ^ (b > c);
        let odd_signs = axes[0].negative() ^ axes[1].negative() ^ axes[2].negative();
        if odd_permutation != odd_signs {
            return Err(RepresentationError::ReflectedFrame);
        }
        Ok(Self(axes))
    }

    pub const fn axes(self) -> [SignedAxis; 3] {
        self.0
    }

    /// Transform any signed integer vector. Widening is not needed for a
    /// permutation; negating i32::MIN is explicitly rejected.
    ///
    /// The caller retains the vector's physical units and is responsible for
    /// applying sensor-axis calibration before calling this method.
    pub fn sensor_to_body(self, sensor: [i32; 3]) -> Result<[i32; 3], RepresentationError> {
        let mut body = [0; 3];
        for (output, axis) in body.iter_mut().zip(self.0) {
            let value = sensor[axis.index()];
            *output = if axis.negative() {
                value
                    .checked_neg()
                    .ok_or(RepresentationError::ArithmeticOverflow)?
            } else {
                value
            };
        }
        Ok(body)
    }
}
