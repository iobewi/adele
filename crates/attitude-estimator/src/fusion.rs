//! ATT-06: pure reference selection, confidence gates and Q40 fusion.
//! Lifecycle/recovery and effective-score scheduling belong to the supervisor.

use crate::accel_reference::{norm_deviation_score, square, Q40_ONE};
use crate::integer_math::{normalize_q40_components, round_series_term, sqrt_floor_q40};
use crate::{
    AccelReference, AccelReferenceError, AccelerationAid, AccelerationSource, BodySample,
    Corrected, UpDirection, MAX_INTERVAL_DOMAIN_US, MIN_INTERVAL_DOMAIN_US, NORM_SCORE_FULL_Q16,
};

pub const DEFAULT_FUSION_TAU_US: u32 = 500_000;
pub const MIN_FUSION_TAU_US: u32 = 100_000;
pub const MAX_FUSION_TAU_US: u32 = 5_000_000;
pub const MIN_REFERENCE_SCORE_Q16: u32 = 32_768;
pub const FULL_INNOVATION_Q40: u64 = 57_563_718_088;
pub const ZERO_INNOVATION_Q40: u64 = 229_860_521_593;
pub const MAX_HINT_UNCERTAINTY_UG: u32 = 20_000;
const MAX_RESIDUAL_UG: i32 = 40_000_000;

/// Caller authorization, not evidence that an acceleration model is correct.
/// Default denies all compensation. Enable a source only after qualification.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum HintPolicy {
    #[default]
    Disabled,
    QualifiedIndependent,
    QualifiedCommandModel,
    QualifiedBoth,
}

impl HintPolicy {
    fn permits(self, source: AccelerationSource) -> bool {
        matches!(
            (self, source),
            (Self::QualifiedBoth, _)
                | (
                    Self::QualifiedIndependent,
                    AccelerationSource::IndependentlyObserved
                )
                | (
                    Self::QualifiedCommandModel,
                    AccelerationSource::CommandModel
                )
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HintRejection {
    DeclaredInvalid,
    TimestampMismatch,
    SourceNotEnabled,
    UncertaintyTooLarge,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HintStatus {
    Absent,
    Rejected(AccelerationSource, HintRejection),
    /// Authorized and structurally usable, not a proof of physical truth.
    /// Reference status and confidence remain separate.
    Selected(AccelerationSource),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FusionError {
    TauOutOfRange,
    IntervalOutOfRange,
    EffectiveScoreOutOfRange,
    InvalidDirection,
}

/// Immutable validated numerical configuration. No timers or motor policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FusionConfig {
    tau_us: u32,
    hint_policy: HintPolicy,
}

impl Default for FusionConfig {
    fn default() -> Self {
        Self {
            tau_us: DEFAULT_FUSION_TAU_US,
            hint_policy: HintPolicy::Disabled,
        }
    }
}

impl FusionConfig {
    pub fn new(tau_us: u32, hint_policy: HintPolicy) -> Result<Self, FusionError> {
        if !(MIN_FUSION_TAU_US..=MAX_FUSION_TAU_US).contains(&tau_us) {
            return Err(FusionError::TauOutOfRange);
        }
        Ok(Self {
            tau_us,
            hint_policy,
        })
    }

    pub const fn tau_us(self) -> u32 {
        self.tau_us
    }

    pub const fn hint_policy(self) -> HintPolicy {
        self.hint_policy
    }

    /// Assess one already-predicted direction and coherent calibrated body sample.
    /// The caller owns timestamps, actual elapsed interval, gyro validity and
    /// initialization. An admitted arithmetic interval is not a timing policy.
    pub fn assess(
        self,
        predicted: UpDirection,
        sample: &BodySample,
        dt_us: u32,
    ) -> Result<FusionAssessment, FusionError> {
        if !(MIN_INTERVAL_DOMAIN_US..=MAX_INTERVAL_DOMAIN_US).contains(&dt_us) {
            return Err(FusionError::IntervalOutOfRange);
        }

        let (reference, hint_status, uncertainty) = select_reference(sample, self.hint_policy);
        let (norm_score_q16, innovation_score_q16) = match reference {
            Ok(reference) => {
                let norm = reference.norm_ug();
                // For a nonzero uncertainty, charge the full radial error plus
                // one ug for physical floor-sqrt quantization.
                let norm_score = if uncertainty == 0 {
                    reference.norm_score_q16()
                } else {
                    norm_deviation_score(norm.abs_diff(1_000_000) + uncertainty + 1)
                };
                // No angle extraction. A norm score below threshold already
                // forbids correction, but retain the innovation diagnostic.
                let delta =
                    core::array::from_fn::<_, 3, _>(|i| reference.up().0[i] - predicted.0[i]);
                let chord = sqrt_floor_q40(delta.iter().map(|&axis| square(axis)).sum());
                // For residual r and true gravity vector g with |r-g|<=e,
                // |r/|r| - g/|g|| <= 2e/|r| by the triangle inequality.
                // Floor physical norm in the denominator, round UP, and
                // charge 17 Q40 LSB (two direction errors <=8 LSB each
                // from normalization plus one chord floor LSB).
                // All numerator/products fit u64 (<2^56).
                let chord_error = if uncertainty == 0 {
                    0
                } else {
                    (2 * u64::from(uncertainty) * Q40_ONE as u64).div_ceil(u64::from(norm)) + 17
                };
                (norm_score, innovation_score(chord + chord_error))
            }
            Err(_) => (0, 0),
        };

        Ok(FusionAssessment {
            predicted,
            reference,
            hint_status,
            norm_score_q16,
            innovation_score_q16,
            dt_us,
            tau_us: self.tau_us,
        })
    }
}

/// Immutable assessment bound to its predicted direction and arithmetic interval.
/// Scores are heuristic, not probabilities or authorization to drive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FusionAssessment {
    predicted: UpDirection,
    reference: Result<AccelReference, AccelReferenceError>,
    hint_status: HintStatus,
    norm_score_q16: u32,
    innovation_score_q16: u32,
    dt_us: u32,
    tau_us: u32,
}

impl FusionAssessment {
    #[inline]
    pub const fn reference(self) -> Result<AccelReference, AccelReferenceError> {
        self.reference
    }

    #[inline]
    pub const fn hint_status(self) -> HintStatus {
        self.hint_status
    }

    #[inline]
    pub const fn norm_score_q16(self) -> u32 {
        self.norm_score_q16
    }

    #[inline]
    pub const fn innovation_score_q16(self) -> u32 {
        self.innovation_score_q16
    }

    #[inline]
    pub fn raw_score_q16(self) -> u32 {
        self.raw_score_ref()
    }

    #[inline]
    pub(super) fn raw_score_ref(&self) -> u32 {
        self.norm_score_q16.min(self.innovation_score_q16)
    }

    /// Apply a caller-scheduled effective score (e.g. recovery ramp).
    /// Cap it by raw confidence. Raw score below half scale always gives
    /// zero correction and returns the predicted direction bit-for-bit.
    /// This does not implement recovery confirmation or a gyro-only timer.
    #[inline]
    pub fn correct(self, scheduled_score_q16: u32) -> Result<FusionUpdate, FusionError> {
        self.correct_borrowed(scheduled_score_q16)
    }

    // Preserve the public by-value interface while allowing the stateful
    // hot path to avoid passing a second copy of the large assessment.
    pub(super) fn correct_borrowed(
        &self,
        scheduled_score_q16: u32,
    ) -> Result<FusionUpdate, FusionError> {
        if scheduled_score_q16 > NORM_SCORE_FULL_Q16 {
            return Err(FusionError::EffectiveScoreOutOfRange);
        }
        let raw = self.raw_score_ref();
        let effective = if raw < MIN_REFERENCE_SCORE_Q16 {
            0
        } else {
            scheduled_score_q16.min(raw)
        };

        // weight=round(dt*q*2^24/(tau+dt)), since q is Q16.
        // Numerator <=10,000*65,536*2^24 <2^54; no wide division.
        let denominator = u64::from(self.tau_us + self.dt_us);
        let weight = (((u64::from(self.dt_us) * u64::from(effective)) << 24) + denominator / 2)
            / denominator;

        let mut up = self.predicted;
        if weight != 0 {
            let reference = self.reference.map_err(|_| FusionError::InvalidDirection)?;
            // Convex Q40 combination, round once per signed component.
            // Products <2^81; k=1 uses an exact shift instead of wide divide.
            let p = core::array::from_fn(|i| {
                round_series_term(
                    i128::from(Q40_ONE - weight as i64) * i128::from(up.0[i])
                        + i128::from(weight) * i128::from(reference.up().0[i]),
                    1,
                )
            });
            up = normalize_blend(p)?;
        }
        Ok(FusionUpdate {
            up,
            effective_score_q16: effective,
            weight_q40: weight,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FusionUpdate {
    pub up: UpDirection,
    pub effective_score_q16: u32,
    pub weight_q40: u64,
}

fn innovation_score(chord: u64) -> u32 {
    if chord <= FULL_INNOVATION_Q40 {
        NORM_SCORE_FULL_Q16
    } else if chord >= ZERO_INNOVATION_Q40 {
        0
    } else {
        let width = ZERO_INNOVATION_Q40 - FULL_INNOVATION_Q40;
        (((ZERO_INNOVATION_Q40 - chord) * u64::from(NORM_SCORE_FULL_Q16) + width / 2) / width)
            as u32
    }
}

fn select_reference(
    sample: &BodySample,
    policy: HintPolicy,
) -> (Result<AccelReference, AccelReferenceError>, HintStatus, u32) {
    let status = match sample.acceleration_aid {
        AccelerationAid::Absent => HintStatus::Absent,
        AccelerationAid::Invalid(source) => {
            HintStatus::Rejected(source, HintRejection::DeclaredInvalid)
        }
        AccelerationAid::Available(hint) => {
            let source = hint.source();
            let rejection = if hint.sample_time() != sample.sample_time {
                Some(HintRejection::TimestampMismatch)
            } else if !policy.permits(source) {
                Some(HintRejection::SourceNotEnabled)
            } else if hint.uncertainty_ug() > MAX_HINT_UNCERTAINTY_UG {
                Some(HintRejection::UncertaintyTooLarge)
            } else {
                None
            };
            if let Some(reason) = rejection {
                HintStatus::Rejected(source, reason)
            } else {
                // Both inputs validated to +/-20e6 per axis. Widen
                // subtraction; residual fits i32 and +/-40e6 domain.
                let reference = match sample.specific_force {
                    Corrected::Available(force) => {
                        let axes = core::array::from_fn(|i| {
                            (i64::from(force.ug()[i]) - i64::from(hint.acceleration_ug()[i])) as i32
                        });
                        AccelReference::from_axes(axes, sample.sample_time, MAX_RESIDUAL_UG)
                    }
                    // Preserve source status; do not fabricate measurements.
                    _ => AccelReference::from_sample(sample),
                };
                return (
                    reference,
                    HintStatus::Selected(source),
                    hint.uncertainty_ug(),
                );
            }
        }
    };
    (AccelReference::from_sample(sample), status, 0)
}

// The convex combination is bounded per-axis by Q40_ONE. Its norm is
// nonzero because confidence gates exclude antipodal references.
// The exact shared normalization kernel preserves the old two-digit
// rounding contract; no wide division is used.
fn normalize_blend(p: [i64; 3]) -> Result<UpDirection, FusionError> {
    if p.iter().any(|v| v.unsigned_abs() > Q40_ONE as u64) {
        return Err(FusionError::InvalidDirection);
    }
    let norm = sqrt_floor_q40(p.iter().map(|&axis| square(axis)).sum());
    if norm == 0 {
        return Err(FusionError::InvalidDirection);
    }
    Ok(UpDirection(normalize_q40_components(p, norm)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_innovation_boundaries() {
        assert_eq!(innovation_score(FULL_INNOVATION_Q40), 65536);
        assert_eq!(innovation_score(ZERO_INNOVATION_Q40), 0);
        let width = ZERO_INNOVATION_Q40 - FULL_INNOVATION_Q40;
        for offset in [
            0,
            1,
            2000000,
            width / 4,
            width / 2,
            width - 2000000,
            width - 1,
            width,
        ] {
            let chord = FULL_INNOVATION_Q40 + offset;
            let expected = ((1.0 - offset as f64 / width as f64) * 65536.0).round() as u32;
            assert_eq!(innovation_score(chord), expected);
        }
    }

    #[test]
    fn normalization_split_matches_wide_oracle() {
        let mut seed = 42_u64;
        for i in 0..100_000 {
            let mut p = [0; 3];
            for v in &mut p {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                *v = ((seed >> 22) as i64 % (2 * Q40_ONE + 1)) - Q40_ONE;
                if i % 2 == 0 {
                    *v >>= i % 40;
                }
            }
            if p == [0; 3] {
                continue;
            }
            let actual = normalize_blend(p).unwrap().0;
            let norm = sqrt_floor_q40(p.iter().map(|&axis| square(axis)).sum()) as i128;
            let expected = p.map(|axis| {
                let n = i128::from(axis) * i128::from(Q40_ONE);
                let rounded = (n.abs() + norm / 2) / norm;
                (rounded * n.signum()) as i64
            });
            assert_eq!(actual, expected);
        }
        // Includes exact axes, small denominator and large residual.
        for p in [
            [1, 0, 0],
            [-1, 0, 0],
            [Q40_ONE, Q40_ONE, Q40_ONE],
            [1, 2, -3],
        ] {
            let actual = normalize_blend(p).unwrap().0;
            let norm = sqrt_floor_q40(p.iter().map(|&axis| square(axis)).sum()) as i128;
            assert_eq!(
                actual,
                p.map(|axis| {
                    let n = i128::from(axis) * i128::from(Q40_ONE);
                    (((n.abs() + norm / 2) / norm) * n.signum()) as i64
                })
            );
        }
        assert_eq!(normalize_blend([0; 3]), Err(FusionError::InvalidDirection));
    }

    // Build through the public calibration/mounting path. The Q40 assertions
    // below deliberately inspect the internal state: a Q30 or angle tolerance
    // would hide exactly the one-LSB regressions found in ATT-06 review.
    fn regression_sample(force: [i32; 3], rate: [i32; 3]) -> BodySample {
        use crate::{
            AngularVelocity, Calibration, InertialSample, Measurement, Mounting, SampleTime,
            SpecificForce,
        };

        Calibration::IDENTITY.correct_and_mount(
            &InertialSample {
                sample_time: SampleTime::from_us(2404),
                specific_force: Measurement::Available(SpecificForce::from_ug(force).unwrap()),
                angular_velocity: Measurement::Available(
                    AngularVelocity::from_mdeg_s(rate).unwrap(),
                ),
                acceleration_aid: AccelerationAid::Absent,
            },
            Mounting::IDENTITY,
        )
    }

    #[test]
    fn convex_blend_rounding_is_bit_exact_in_both_signs() {
        // Independent fixture: Python arbitrary-precision integers, isqrt,
        // nearest signed quotient (ties away). The widened convex numerator
        // is rounded once, then normalized by a separate exact quotient.
        // Truncating the blend changes the Y component by one Q40 LSB.
        for sign in [1, -1] {
            let initial = regression_sample([12_000, -15_000, 1_000_000].map(|v| sign * v), [0; 3]);
            let p = AccelReference::from_sample(&initial)
                .unwrap()
                .up()
                .predict(initial.angular_velocity, 2404)
                .unwrap();
            assert_eq!(
                p.0,
                [13_191_705_888, -16_489_632_360, 1_099_308_824_005].map(|v| i64::from(sign) * v)
            );
            let sample = regression_sample([20_000, 10_000, 1_000_000].map(|v| sign * v), [0; 3]);
            let a = FusionConfig::default().assess(p, &sample, 2404).unwrap();
            assert_eq!(a.raw_score_q16(), NORM_SCORE_FULL_Q16);
            let result = a.correct(NORM_SCORE_FULL_Q16).unwrap();
            assert_eq!(result.weight_q40, 5_261_156_267);
            assert_eq!(
                result.up.0,
                [13_233_802_188, -16_358_157_982, 1_099_310_282_297].map(|v| i64::from(sign) * v)
            );
        }
    }

    #[test]
    fn zero_weight_preserves_non_idempotent_prediction_bit_for_bit() {
        // Exact Q40 fixture from an admitted mixed-axis gyro prediction.
        // Its norm is already within contract, but normalizing it again
        // changes Z from 1_097_559_962_727 to 1_097_559_962_728.
        let initial = regression_sample([21_831, -59_293, 1_000_000], [94_757, -12_998, -83_237]);
        let p = AccelReference::from_sample(&initial)
            .unwrap()
            .up()
            .predict(initial.angular_velocity, 2404)
            .unwrap();
        assert_eq!(p.0, [24_773_639_822, -60_615_300_076, 1_097_559_962_727]);
        // Check both paths with a geometrically available reference:
        // caller schedules zero, or innovation rejects a valid force.
        for (force, scheduled, expected_raw) in [
            ([21_831, -59_293, 1_000_000], 0, NORM_SCORE_FULL_Q16),
            ([-21_831, 59_293, -1_000_000], NORM_SCORE_FULL_Q16, 0),
        ] {
            let sample = regression_sample(force, [0; 3]);
            let a = FusionConfig::default().assess(p, &sample, 2404).unwrap();
            assert!(a.reference().is_ok());
            assert_eq!(a.raw_score_q16(), expected_raw);
            let result = a.correct(scheduled).unwrap();
            assert_eq!(result.effective_score_q16, 0);
            assert_eq!(result.weight_q40, 0);
            assert_eq!(result.up.0, p.0);
        }
    }
}
