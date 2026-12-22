//! ATT-04 apparent gravity reference from calibrated body-frame specific force.
//!
//! Specific force is not a direct measurement of gravity during translation.
//! Reference construction does not apply an acceleration aid, compute
//! innovation or authorize control. It returns a geometric reference and a
//! norm-only heuristic for later fusion. UpDirection also exposes pure ATT-05
//! numerical propagation independently of reference construction.

use crate::integer_math::{normalize_q40_components, sqrt_floor_q40, sqrt_floor_u64};
use crate::{
    BodySample, BodySpecificForce, Corrected, SampleTime, MAX_CORRECTED_SPECIFIC_FORCE_UG,
};

pub(super) const Q40_ONE: i64 = 1_i64 << 40;
const Q40_TO_Q30_SHIFT: u32 = 10;
const SINGULAR_LATERAL_Q40: i64 = 95_828_752_579; // round(sin(5 deg) * 2^40)

/// Reference norm below this threshold is unavailable, including zero.
pub const MIN_REFERENCE_NORM_UG: u32 = 250_000;
/// Full norm score for |norm - 1g| <= 0.05g.
pub const FULL_NORM_ERROR_UG: u32 = 50_000;
/// Zero norm score for |norm - 1g| >= 0.15g.
pub const ZERO_NORM_ERROR_UG: u32 = 150_000;
/// Inclusive full-scale Q16 score, not a probability.
pub const NORM_SCORE_FULL_Q16: u32 = 65_536;

/// No usable geometric accelerometer reference.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AccelReferenceError {
    Missing,
    Saturated,
    Invalid,
    OutOfCorrectedDomain,
    NormTooSmall,
}

/// Pitch extraction is unavailable near the body X axis.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PitchError {
    NearSingularity,
}

/// Unit up-direction in body coordinates, internally signed Q40.
///
/// A reference derived from accelerometer specific force can be physically
/// wrong under linear acceleration; it is not an authoritative attitude.
/// Public Q30 projection is rounded for consumers and must not be fed back
/// into internal prediction or future fusion state.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct UpDirection(pub(super) [i64; 3]);

impl UpDirection {
    /// Predict the next up-direction using the corrected body-frame gyro as
    /// constant over the preceding interval (500..=10,000 us).
    ///
    /// Pure numerical operation: no timestamps, fusion, initialization,
    /// freshness or motor eligibility. The caller must compute the actual
    /// elapsed interval without narrowing/wrapping and enforce supervision.
    /// On rejection the input direction remains unchanged.
    pub fn predict(
        self,
        angular_velocity: Corrected<crate::BodyAngularVelocity>,
        dt_us: u32,
    ) -> Result<Self, crate::PredictionError> {
        crate::prediction::predict_q40(self.0, angular_velocity, dt_us).map(Self)
    }

    /// Public signed Q30 projection, components within +/-2^30.
    pub fn q30(self) -> [i32; 3] {
        self.0
            .map(|axis| round_shift(axis, Q40_TO_Q30_SHIFT) as i32)
    }

    /// Geometric upper hemisphere only, not a robot arming condition.
    pub const fn upright_hemisphere(self) -> bool {
        self.0[2] > 0
    }

    /// Body pitch in millidegrees, positive nose down around +Y.
    ///
    /// atan2(-u_x, sqrt(u_y^2+u_z^2)), in [-90,000, 90,000].
    /// Near +/-90 degrees pitch is unavailable, while the vector is retained.
    /// Inverted attitudes may have zero pitch; check the hemisphere separately.
    pub fn pitch_mdeg(self) -> Result<i32, PitchError> {
        let [x, y, z] = self.0;
        let lateral = sqrt_floor_q40(square(y) + square(z)) as i64;
        if lateral < SINGULAR_LATERAL_Q40 {
            return Err(PitchError::NearSingularity);
        }
        let microdegrees = cordic_atan2_nonnegative_x(-x, lateral);
        // Nearest mdeg, ties away from zero. CORDIC result fits i32.
        Ok(microdegrees_to_mdeg(microdegrees))
    }

    /// Pitch and projected gyro rate in (mdeg, mdeg/s), sharing the lateral
    /// norm. The rate is gyro kinematics, not a derivative of the correction.
    pub fn pitch_and_rate(
        self,
        angular_velocity: crate::BodyAngularVelocity,
    ) -> Result<(i32, i32), PitchError> {
        let [x, y, z] = self.0;
        let lateral = sqrt_floor_q40(square(y) + square(z)) as i64;
        if lateral < SINGULAR_LATERAL_Q40 {
            return Err(PitchError::NearSingularity);
        }
        let microdegrees = cordic_atan2_nonnegative_x(-x, lateral);
        let pitch = microdegrees_to_mdeg(microdegrees);
        // |numerator| <= 2 * 2e6 * 2^40 < i64::MAX. No wide division.
        let [_, wy, wz] = angular_velocity.mdeg_s().map(i64::from);
        let numerator = wy * z - wz * y;
        let magnitude = (numerator.unsigned_abs() + lateral as u64 / 2) / lateral as u64;
        let rate = if numerator < 0 {
            -(magnitude as i32)
        } else {
            magnitude as i32
        };
        Ok((pitch, rate))
    }
}

/// One apparent gravity reference associated with a coherent sample.
/// Direct constructors are uncompensated; ATT-06 may construct a residual
/// reference after subtracting an explicitly authorized IMU-point hint.
///
/// A score of zero can coexist with a geometric direction: a high norm is
/// not necessarily a malformed measurement. No correction is authorized here.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AccelReference {
    sample_time: SampleTime,
    up: UpDirection,
    norm_ug: u32,
    norm_score_q16: u32,
}

impl AccelReference {
    /// Extract calibrated, mounted specific force. Other sources are ignored:
    /// the attached acceleration aid is deliberately not applied in ATT-04.
    pub fn from_sample(sample: &BodySample) -> Result<Self, AccelReferenceError> {
        let force = match sample.specific_force {
            Corrected::Available(force) => force,
            Corrected::Missing => return Err(AccelReferenceError::Missing),
            Corrected::Saturated => return Err(AccelReferenceError::Saturated),
            Corrected::Invalid => return Err(AccelReferenceError::Invalid),
            Corrected::OutOfCorrectedDomain => {
                return Err(AccelReferenceError::OutOfCorrectedDomain);
            }
        };
        Self::from_force(force, sample.sample_time)
    }

    /// Construct a reference from validated body-frame specific force.
    pub fn from_force(
        force: BodySpecificForce,
        sample_time: SampleTime,
    ) -> Result<Self, AccelReferenceError> {
        Self::from_axes(force.ug(), sample_time, MAX_CORRECTED_SPECIFIC_FORCE_UG)
    }

    // Shared with ATT-06 compensated residuals (max 40e6 ug per axis).
    pub(super) fn from_axes(
        axes: [i32; 3],
        sample_time: SampleTime,
        limit: i32,
    ) -> Result<Self, AccelReferenceError> {
        // Three squares <= 4.8e15, even for compensated residuals.
        if axes.iter().any(|v| !(-limit..=limit).contains(v)) {
            return Err(AccelReferenceError::OutOfCorrectedDomain);
        }
        let squared: u64 = axes
            .iter()
            .map(|&v| {
                let v = i64::from(v);
                (v * v) as u64
            })
            .sum();
        let norm_ug = sqrt_floor_u64(squared) as u32;
        if norm_ug < MIN_REFERENCE_NORM_UG {
            return Err(AccelReferenceError::NormTooSmall);
        }

        Ok(Self {
            sample_time,
            up: normalize_physical(axes),
            norm_ug,
            norm_score_q16: norm_score(norm_ug),
        })
    }

    pub const fn sample_time(self) -> SampleTime {
        self.sample_time
    }

    pub const fn up(self) -> UpDirection {
        self.up
    }

    /// Floor of the selected physical reference norm, in micro-g.
    pub const fn norm_ug(self) -> u32 {
        self.norm_ug
    }

    /// Norm-only heuristic, 0..=65536, not total fusion confidence.
    /// A fusion assessment separately charges the hint uncertainty.
    pub const fn norm_score_q16(self) -> u32 {
        self.norm_score_q16
    }

    pub fn pitch_mdeg(self) -> Result<i32, PitchError> {
        self.up.pitch_mdeg()
    }
}

pub(super) fn square(value: i64) -> u128 {
    let magnitude = u128::from(value.unsigned_abs());
    magnitude * magnitude
}

// Denominator is positive and all products are bounded by <2^82 here.
#[cfg(test)]
fn div_round(numerator: i128, denominator: i128) -> i128 {
    let quotient = numerator / denominator;
    let remainder = numerator % denominator;
    if remainder.unsigned_abs() * 2 >= denominator as u128 {
        quotient + if numerator < 0 { -1 } else { 1 }
    } else {
        quotient
    }
}

// CORDIC angles have magnitude <=90e6 microdegrees. Round once using a
// narrow positive quotient; exact signed ties away from zero.
fn microdegrees_to_mdeg(value: i64) -> i32 {
    let magnitude = ((value.unsigned_abs() + 500) / 1000) as i32;
    if value < 0 {
        -magnitude
    } else {
        magnitude
    }
}

// Nearest signed shift with ties away from zero; called only for shifts 0..24,
// and magnitudes <2^42.
fn round_shift(value: i64, shift: u32) -> i64 {
    if shift == 0 {
        return value;
    }
    let magnitude = (value.unsigned_abs() + (1_u64 << (shift - 1))) >> shift;
    if value < 0 {
        -(magnitude as i64)
    } else {
        magnitude as i64
    }
}

// Precondition: validated physical components with norm >= 250,000 ug.
// The largest magnitude is nonzero and <=40,000,000 <2^26. A common shift
// makes its magnitude lie in [2^39,2^40), without altering direction.
// Sum of squares <3*2^80 <2^82; normalization products <2^80.
// Floor sqrt >= max component magnitude, so the rounded result is <=2^40.
fn normalize_physical(axes: [i32; 3]) -> UpDirection {
    let max = axes
        .iter()
        .map(|axis| axis.unsigned_abs())
        .fold(0, u32::max);
    let shift = 39 - (31 - max.leading_zeros());
    let scaled = axes.map(|axis| i64::from(axis) << shift);
    let norm = sqrt_floor_q40(scaled.iter().map(|&axis| square(axis)).sum());
    UpDirection(normalize_q40_components(scaled, norm))
}

fn norm_score(norm_ug: u32) -> u32 {
    norm_deviation_score(norm_ug.abs_diff(1_000_000))
}

pub(super) fn norm_deviation_score(deviation: u32) -> u32 {
    if deviation <= FULL_NORM_ERROR_UG {
        NORM_SCORE_FULL_Q16
    } else if deviation >= ZERO_NORM_ERROR_UG {
        0
    } else {
        let width = ZERO_NORM_ERROR_UG - FULL_NORM_ERROR_UG;
        let remaining = ZERO_NORM_ERROR_UG - deviation;
        // Product <= 100,000*65,536 < 2^33.
        ((u64::from(remaining) * u64::from(NORM_SCORE_FULL_Q16) + u64::from(width / 2))
            / u64::from(width)) as u32
    }
}

// round(atan(2^-k) * 180/pi * 1e6), k=0..23. Source-independent
// mathematical constants; no runtime floating point.
const ATAN_MICRODEG: [i64; 24] = [
    45_000_000, 26_565_051, 14_036_243, 7_125_016, 3_576_334, 1_789_911, 895_174, 447_614, 223_811,
    111_906, 55_953, 27_976, 13_988, 6_994, 3_497, 1_749, 874, 437, 219, 109, 55, 27, 14, 7,
];

// Vectoring for x>0. Inputs are Q40 and the CORDIC gain is <1.647.
// Intermediates are well within i64. Special y=0 case leaves the accumulated
// angle unchanged; otherwise always execute 24 bounded iterations.
fn cordic_atan2_nonnegative_x(mut y: i64, mut x: i64) -> i64 {
    let mut angle = 0;
    for (shift, step_angle) in ATAN_MICRODEG.into_iter().enumerate() {
        let dx = round_shift(y, shift as u32);
        let dy = round_shift(x, shift as u32);
        if y > 0 {
            x += dx;
            y -= dy;
            angle += step_angle;
        } else if y < 0 {
            x -= dx;
            y += dy;
            angle -= step_angle;
        }
    }
    angle
}

#[cfg(test)]
mod tests {
    use super::*;

    // Independent integer fixtures: common scale, exact integer square root,
    // then nearest signed quotient (ties away from zero). These assert the
    // rounding contract, rather than only the norm and direction tolerances.
    #[test]
    fn normalization_rounds_components_bit_exactly() {
        for (axes, expected) in [
            ([1, 2, 1_000_000], [1_099_512, 2_199_023, 1_099_511_627_774]),
            (
                [-1, -2, 1_000_000],
                [-1_099_512, -2_199_023, 1_099_511_627_774],
            ),
            ([9, 0, 1_000_000], [9_895_605, 0, 1_099_511_627_732]),
            ([-9, 0, 1_000_000], [-9_895_605, 0, 1_099_511_627_732]),
        ] {
            assert_eq!(normalize_physical(axes).0, expected);
        }
    }

    #[test]
    fn public_projection_rounds_components_bit_exactly() {
        assert_eq!(
            normalize_physical([1, 2, 1_000_000]).q30(),
            [1_074, 2_147, 1_073_741_824]
        );
        assert_eq!(
            normalize_physical([-1, -2, 1_000_000]).q30(),
            [-1_074, -2_147, 1_073_741_824]
        );
        // White-box half-LSB boundaries in the Q40 -> Q30 conversion.
        for (input, expected) in [(511, 0), (512, 1), (513, 1), (1536, 2)] {
            assert_eq!(
                UpDirection([input, -input, 0]).q30(),
                [expected, -expected, 0]
            );
        }
    }

    #[test]
    fn pitch_rounds_microdegrees_to_nearest_millidegree() {
        // Independent CORDIC reference: these nonzero inputs yield +/-515
        // microdegrees, so truncation would incorrectly return zero.
        for sign in [-1, 1] {
            let up = normalize_physical([-sign * 9, 0, 1_000_000]);
            assert_eq!(up.pitch_mdeg(), Ok(sign));
        }
        for (input, expected) in [(499, 0), (500, 1), (501, 1), (1500, 2)] {
            assert_eq!(div_round(input, 1_000), expected);
            assert_eq!(div_round(-input, 1_000), -expected);
        }
    }

    #[test]
    fn cordic_rounds_both_signed_shifts_bit_exactly() {
        // Fixtures constructed near vectoring decision boundaries. The
        // integer oracle uses mathematical nearest signed division by 2^k
        // and independently rounded atan constants. Arithmetic-right-shift
        // truncation of either update changes at least one final angle.
        for (y, x, expected) in [
            (88_028_681_907, 1_095_982_103_310, 4_592_108),
            (795_975_081_455, 758_517_955_830, 46_380_335),
        ] {
            assert_eq!(cordic_atan2_nonnegative_x(y, x), expected);
            assert_eq!(cordic_atan2_nonnegative_x(-y, x), -expected);
        }
    }

    #[test]
    fn singularity_uses_strict_integer_threshold() {
        let threshold = 95_828_752_579_i64;
        for lateral in [threshold - 1, threshold, threshold + 1] {
            let x = sqrt_floor_q40(square(Q40_ONE) - square(lateral)) as i64;
            for sign in [-1, 1] {
                for (y, z) in [(lateral, 0), (0, lateral)] {
                    let result = UpDirection([sign * x, y, z]).pitch_mdeg();
                    assert_eq!(result.is_err(), lateral < threshold);
                }
            }
        }
    }

    #[test]
    fn sqrt_floor_exact_brackets_and_integer_limits() {
        for bits in [32, 42] {
            let max_root = (1_u128 << bits) - 1;
            let sqrt = |value| {
                if bits == 32 {
                    u128::from(sqrt_floor_u64(value as u64))
                } else {
                    u128::from(sqrt_floor_q40(value))
                }
            };
            for k in [
                0,
                1,
                2,
                3,
                10,
                250_000,
                1_000_000,
                1_u128 << (bits - 1),
                max_root,
            ] {
                let squared = k * k;
                for value in [squared.saturating_sub(1), squared, squared + 1] {
                    let root = sqrt(value);
                    assert!(root * root <= value);
                    if root < max_root {
                        assert!((root + 1) * (root + 1) > value);
                    }
                }
            }
            let max = (1_u128 << (2 * bits)) - 1;
            assert_eq!(sqrt(max), max_root);
        }
    }

    #[test]
    fn internal_q40_norm_error_no_more_than_eight_lsb() {
        let unit = Q40_ONE as u128;
        for a in [
            -16_000_000,
            -1_000_000,
            -250_000,
            0,
            250_000,
            1_000_000,
            16_000_000,
        ] {
            for b in [-16_000_000, -250_000, 0, 250_000, 16_000_000] {
                for c in [-16_000_000, -250_000, 0, 250_000, 16_000_000] {
                    if [a, b, c] == [0; 3] {
                        continue;
                    }
                    let u = normalize_physical([a, b, c]);
                    let sum: u128 = u.0.iter().map(|&v| square(v)).sum();
                    assert!(sum >= (unit - 8) * (unit - 8));
                    assert!(sum <= (unit + 8) * (unit + 8));
                    assert!(u.0.iter().all(|v| v.unsigned_abs() <= Q40_ONE as u64));
                }
            }
        }
    }

    #[test]
    fn narrow_pitch_rounding_matches_wide_oracle() {
        for v in [
            -90_000_000_i64,
            -89_999_500,
            -1500,
            -501,
            -500,
            -499,
            -1,
            0,
            1,
            499,
            500,
            501,
            1500,
            89_999_500,
            90_000_000,
        ] {
            assert_eq!(
                microdegrees_to_mdeg(v),
                div_round(i128::from(v), 1000) as i32
            );
        }
        let mut seed = 7_u64;
        for _ in 0..100_000 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            let v = ((seed >> 32) % 180_000_001) as i64 - 90_000_000;
            assert_eq!(
                microdegrees_to_mdeg(v),
                div_round(i128::from(v), 1000) as i32
            );
        }
    }
}
