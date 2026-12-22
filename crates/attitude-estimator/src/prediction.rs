//! ATT-05 pure Q40 gyroscope propagation (design section 5).
//!
//! No time history or estimator state machine. The caller supplies an
//! admitted interval and the current corrected body-frame gyro (zero-order
//! hold over the preceding interval).

use crate::accel_reference::{square, Q40_ONE};
use crate::integer_math::{normalize_q40_components, round_series_term, sqrt_floor_q40};
use crate::{
    BodyAngularVelocity, Corrected, MAX_CORRECTED_ANGULAR_RATE_NORM_MDEG_S, MAX_INTERVAL_DOMAIN_US,
    MIN_INTERVAL_DOMAIN_US,
};

const RAD_PER_DEG_Q40: u64 = 19_190_098_069;
const RATE_TIME_DENOMINATOR: u64 = 1_000_000_000;
const MAX_PREDICTED_COMPONENT: i64 = Q40_ONE * 142 / 100;

/// Rejected numerical prediction; none of these errors authorizes control.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PredictionError {
    IntervalOutOfRange,
    Missing,
    Saturated,
    Invalid,
    OutOfCorrectedDomain,
    /// Defensive internal geometry check (unreachable for valid directions
    /// and gyro inputs under the documented arithmetic bounds).
    InvalidDirection,
}

pub(super) fn predict_q40(
    up: [i64; 3],
    angular_velocity: Corrected<BodyAngularVelocity>,
    dt_us: u32,
) -> Result<[i64; 3], PredictionError> {
    if !(MIN_INTERVAL_DOMAIN_US..=MAX_INTERVAL_DOMAIN_US).contains(&dt_us) {
        return Err(PredictionError::IntervalOutOfRange);
    }
    let rate = match angular_velocity {
        Corrected::Available(rate) => rate.mdeg_s(),
        Corrected::Missing => return Err(PredictionError::Missing),
        Corrected::Saturated => return Err(PredictionError::Saturated),
        Corrected::Invalid => return Err(PredictionError::Invalid),
        Corrected::OutOfCorrectedDomain => return Err(PredictionError::OutOfCorrectedDomain),
    };
    // BodyAngularVelocity already enforces this domain through calibration and
    // proper mounting. Retain the defensive check; sum <= 3*(2e6)^2 in i64.
    let limit = MAX_CORRECTED_ANGULAR_RATE_NORM_MDEG_S;
    if rate.iter().any(|v| !(-limit..=limit).contains(v))
        || rate.iter().map(|&v| i64::from(v).pow(2)).sum::<i64>() > i64::from(limit).pow(2)
    {
        return Err(PredictionError::OutOfCorrectedDomain);
    }

    // Only the private UpDirection representation reaches this function.
    // Validate its component and norm invariants before cross products.
    if up.iter().any(|v| v.unsigned_abs() > Q40_ONE as u64) {
        return Err(PredictionError::InvalidDirection);
    }
    let norm_squared: u128 = up.iter().map(|&v| square(v)).sum();
    if norm_squared < square(Q40_ONE - 8) || norm_squared > square(Q40_ONE + 8) {
        return Err(PredictionError::InvalidDirection);
    }

    let d = displacement_q40(rate, dt_us);
    let p = exponential_step(up, d);
    normalize_predicted(p)
}

fn displacement_q40(rate: [i32; 3], dt_us: u32) -> [i64; 3] {
    // Each numerator <= 2e6*10,000*19,190,098,069 < 2^69.
    // Corrected vector norm <= 2e6 => |d| <=20 degrees + Q40 rounding,
    // hence |d| < 0.35*2^40 and narrowing to i64 is safe.
    // C = 19*D + 190,098,069, D=1e9. With a=|rate|*dt <=20e9,
    // a*(C%D) <=3.802e18 <2^62. Integer part a*(C/D) is exact;
    // round only the remainder product, then restore sign.
    rate.map(|axis| {
        let a = u64::from(axis.unsigned_abs()) * u64::from(dt_us);
        let magnitude = a * (RAD_PER_DEG_Q40 / RATE_TIME_DENOMINATOR)
            + (a * (RAD_PER_DEG_Q40 % RATE_TIME_DENOMINATOR) + RATE_TIME_DENOMINATOR / 2)
                / RATE_TIME_DENOMINATOR;
        if axis < 0 {
            -(magnitude as i64)
        } else {
            magnitude as i64
        }
    })
}

// A*v = -(d cross v); widen before multiplying and subtracting.
// The term norm is bounded by 0.35^k/k! plus rounding margin.
// Each cross component has magnitude <2^81; divide ONCE by k*2^40.
fn exponential_step(up: [i64; 3], d: [i64; 3]) -> [i64; 3] {
    let mut term = up;
    let mut predicted = up;
    let d = d.map(i128::from);
    for k in 1..=5 {
        let v = term.map(i128::from);
        let cross = [
            d[2] * v[1] - d[1] * v[2],
            d[0] * v[2] - d[2] * v[0],
            d[1] * v[0] - d[0] * v[1],
        ];
        term = cross.map(|axis| round_series_term(axis, k));
        // Sum of term norms <= exp(0.35)*2^40 plus rounding margin
        // <1.42*2^40, far within i64; neither term nor sum uses Q30.
        for axis in 0..3 {
            predicted[axis] += term[axis];
        }
    }
    predicted
}

fn normalize_predicted(p: [i64; 3]) -> Result<[i64; 3], PredictionError> {
    if p.iter()
        .any(|v| v.unsigned_abs() > MAX_PREDICTED_COMPONENT as u64)
    {
        return Err(PredictionError::InvalidDirection);
    }
    // Components are already scaled in Q40; squared sum <2^83.
    let norm = sqrt_floor_q40(p.iter().map(|&axis| square(axis)).sum());
    if norm == 0 {
        return Err(PredictionError::InvalidDirection);
    }
    // Integer sqrt >= max |component|, so normalized magnitude <=2^40.
    // Products <2^81; signed nearest rounding, ties away from zero.
    Ok(normalize_q40_components(p, norm))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{AngularVelocity, GyroCalibration, Mounting};

    const SCALE: i128 = 1_i128 << 40;

    // Independent helpers: floor quotient, binary-search sqrt and dense
    // skew-matrix multiplication, not the production helpers/cross code.
    fn nearest(n: i128, d: i128) -> i128 {
        let q = n.div_euclid(d);
        let twice = 2 * n.rem_euclid(d);
        if twice > d || (twice == d && n >= 0) {
            q + 1
        } else {
            q
        }
    }

    fn root_floor(n: i128) -> i128 {
        let mut lo = 0_i128;
        let mut hi = 1_i128 << 42;
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if mid * mid <= n {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    fn oracle_normalize(p: [i64; 3]) -> [i64; 3] {
        let p = p.map(i128::from);
        let norm = root_floor(p.iter().map(|v| v * v).sum());
        p.map(|v| nearest(v * SCALE, norm) as i64)
    }

    fn oracle_increment(rates: [i32; 3], dt: u32) -> [i64; 3] {
        let factor = (SCALE as f64 * core::f64::consts::PI / 180.0).round() as i128;
        rates.map(|rate| nearest(i128::from(dt) * i128::from(rate) * factor, 1_000_000_000) as i64)
    }

    fn oracle_step(up: [i64; 3], d: [i64; 3]) -> [i64; 3] {
        let [x, y, z] = d.map(i128::from);
        let matrix = [[0, z, -y], [-z, 0, x], [y, -x, 0]];
        let mut result = up.map(i128::from);
        let mut term = result;
        for order in 1..=5 {
            term = matrix.map(|row| {
                let product = row.into_iter().zip(term).map(|(a, b)| a * b).sum();
                nearest(product, order * SCALE)
            });
            result = core::array::from_fn(|i| result[i] + term[i]);
        }
        result.map(|v| v as i64)
    }

    fn input(rate: [i32; 3]) -> Corrected<BodyAngularVelocity> {
        Corrected::Available(
            GyroCalibration::IDENTITY
                .correct(AngularVelocity::from_mdeg_s(rate).unwrap())
                .unwrap()
                .to_body(Mounting::IDENTITY)
                .unwrap(),
        )
    }

    #[test]
    fn increments_bit_exact_and_signed_at_boundaries() {
        assert_eq!(RAD_PER_DEG_Q40, 19_190_098_069);
        assert_eq!(displacement_q40([1, -1, 0], 500), [9595, -9595, 0]);
        for rates in [
            [1, -1, 1],
            [2_000_000, 0, 0],
            [-1_200_000, 1_600_000, 0],
            [-999, 5123, -321],
        ] {
            for dt in [500, 999, 2404, 5000, 10_000] {
                assert_eq!(displacement_q40(rates, dt), oracle_increment(rates, dt));
            }
        }
    }

    #[test]
    fn complete_q40_recurrence_bit_exact_and_internal_norm_bounded() {
        let mut seed = 0xabcdef01_u32;
        let mut random = || {
            seed = seed.wrapping_mul(22_695_477).wrapping_add(1);
            seed
        };
        let mut up = [0, 0, SCALE as i64];
        let mut worst_norm_lsb = 0.0_f64;
        for i in 0..5000 {
            let rate = if i % 23 == 0 {
                [1_200_000, -1_600_000, 0]
            } else {
                core::array::from_fn(|_| (random() % 2_000_001) as i32 - 1_000_000)
            };
            let dt = 500 + random() % 9501;
            let increment = oracle_increment(rate, dt);
            let pre = oracle_step(up, increment);
            assert_eq!(exponential_step(up, increment), pre);
            assert_eq!(normalize_predicted(pre), Ok(oracle_normalize(pre)));
            let actual = predict_q40(up, input(rate), dt).unwrap();
            assert_eq!(actual, oracle_normalize(pre), "step {i}");
            let squared: i128 = actual.iter().map(|&v| i128::from(v).pow(2)).sum();
            assert!((SCALE - 8).pow(2) <= squared && squared <= (SCALE + 8).pow(2));
            assert!(actual.iter().all(|v| v.unsigned_abs() <= SCALE as u64));
            worst_norm_lsb = worst_norm_lsb.max(((squared as f64).sqrt() - SCALE as f64).abs());
            up = actual;
        }
        assert!(worst_norm_lsb <= 8.0);
    }

    #[test]
    fn defensive_input_norm_boundary_remains_eight_lsb() {
        let gyro = input([0; 3]);
        assert!(predict_q40([Q40_ONE - 8, 0, 0], gyro, 500).is_ok());
        assert_eq!(
            predict_q40([Q40_ONE - 9, 0, 0], gyro, 500),
            Err(PredictionError::InvalidDirection)
        );
    }

    #[test]
    fn defensive_geometry_checks_reject_before_unsafe_products() {
        let gyro = input([1, 0, 0]);
        for up in [
            [0; 3],
            [i64::MIN, 0, 0],
            [i64::MAX; 3],
            [SCALE as i64; 3],
            [1, 0, 0],
        ] {
            assert_eq!(
                predict_q40(up, gyro, 500),
                Err(PredictionError::InvalidDirection)
            );
        }
        for pre in [[0; 3], [i64::MIN, 0, 0], [i64::MAX; 3]] {
            assert_eq!(
                normalize_predicted(pre),
                Err(PredictionError::InvalidDirection)
            );
        }
    }

    #[test]
    fn decomposed_displacement_matches_wide_oracle() {
        let mut seed = 42_u64;
        for i in 0..300_000 {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            let dt = if i % 3 == 0 {
                500
            } else if i % 3 == 1 {
                10_000
            } else {
                500 + (seed % 9501) as u32
            };
            let rate = core::array::from_fn(|_| {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                ((seed >> 32) % 4_000_001) as i32 - 2_000_000
            });
            let expected = rate.map(|a| {
                nearest(
                    i128::from(a) * i128::from(dt) * 19_190_098_069,
                    1_000_000_000,
                ) as i64
            });
            assert_eq!(displacement_q40(rate, dt), expected);
        }
        for dt in [500, 501, 2404, 9999, 10000] {
            for rate in [-2_000_000, -1_999_999, -1, 0, 1, 1_999_999, 2_000_000] {
                assert_eq!(
                    displacement_q40([rate; 3], dt),
                    [nearest(
                        i128::from(rate) * i128::from(dt) * 19_190_098_069,
                        1_000_000_000
                    ) as i64; 3]
                );
            }
        }
        // Exact half-tie: a=500,000,000 since C is coprime to 1e9.
        assert_eq!(
            displacement_q40([50000, -50000, 0], 10000),
            [9_595_049_035, -9_595_049_035, 0]
        );
    }
}
