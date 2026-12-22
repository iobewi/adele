//! Exact, bounded integer arithmetic for the Q40 estimator.
//! No changes to the rounding, scaling or mathematical contracts.

/// Floor square root of the physical squared norm, covering all u64 inputs.
/// The admitted physical squared norm is at most 1.2e15 (<2^51).
pub(super) fn sqrt_floor_u64(value: u64) -> u64 {
    value.isqrt()
}

/// Floor square root of an already-scaled squared norm (<2^84).
///
/// All production callers are below 2^83. For a wide input, take the upper
/// 64 bits after dropping 20 low bits; a narrow square root gives the upper
/// root bits, then one residual quotient and at most one decrement recover
/// the exact floor. No 128-bit division or wide restoring loop is needed.
pub(super) fn sqrt_floor_q40(value: u128) -> u64 {
    debug_assert!(value < (1_u128 << 84));
    if value <= u128::from(u64::MAX) {
        return sqrt_floor_u64(value as u64);
    }

    // Write N = a*B^2 + b where B=2^10, a<2^64 and b<B^2.
    // r=floor(sqrt(a)); base=r*B. N>u64::MAX implies base>=2^32.
    // The true integer root is base+m, 0<=m<B.
    const SHIFT: u32 = 20;
    const LOW_MASK: u64 = (1_u64 << SHIFT) - 1;
    let a = (value >> SHIFT) as u64;
    let r = sqrt_floor_u64(a);
    let base = r << (SHIFT / 2);
    // N-base^2 = (a-r^2)*B^2+b <2^54. r^2 fits u64.
    let residual = ((a - r * r) << SHIFT) | (value as u64 & LOW_MASK);
    let twice_base = base << 1;
    let q = residual / twice_base;
    // q>=m. From residual < 2*base*(m+1)+(m+1)^2 and
    // (m+1)^2<=2^20<2*base, q<=m+1. Thus q<=1024.
    // Comparing q^2 to the residual after 2*base*q determines whether
    // base+q overshoots; exactly one correction suffices.
    let leftover = residual - twice_base * q;
    if q * q > leftover {
        base + q - 1
    } else {
        base + q
    }
}

/// Round signed cross product divided by k*2^40, ties away from zero.
///
/// Precondition: |value|<2^81, 1<=k<=5. For magnitude n and positive
/// denominator D, round(n/D)=floor((n+D/2)/D). Factor D=k*2^40:
/// floor((n+D/2)/D)=floor(floor((n+D/2)/2^40)/k). The first floor
/// is an unsigned shift and the remaining quotient fits u64 (<2^42).
/// There is no intermediate rounding and no 128-bit division.
pub(super) fn round_series_term(value: i128, k: u64) -> i64 {
    debug_assert!((1..=5).contains(&k));
    debug_assert!(value.unsigned_abs() < (1_u128 << 81));
    let biased = value.unsigned_abs() + (u128::from(k) << 39);
    let magnitude = ((biased >> 40) as u64 / k) as i64;
    if value < 0 {
        -magnitude
    } else {
        magnitude
    }
}

/// Round (axis*2^40)/norm, nearest ties away, for three admitted components.
/// Compute one shared reciprocal using two narrow quotients, then obtain
/// each exact rounded quotient with at most two remainder corrections.
///
/// Precondition: |axis| <= 1.42*2^40, |axis| <= norm, 0 < norm < 2^42.
/// For the production domain norm >= 2^39, R=floor(2^80/norm) fits u64.
/// R is formed in base 2^20 without a wide division. For a=|axis|,
/// q=floor((a*R+2^39)/2^40) underestimates the desired nearest quotient by
/// at most two: the unrounded difference is < a/2^40 <= 1.42.
/// Comparing the remainder of (a*2^40+floor(norm/2)) to norm recovers
/// the exact quotient. Small defensive/test vectors use the original exact
/// two-digit quotient, avoiding a reciprocal that could exceed u64.
pub(super) fn normalize_q40_components(axes: [i64; 3], norm: u64) -> [i64; 3] {
    debug_assert!(norm > 0 && norm < (1_u64 << 42));
    debug_assert!(axes
        .iter()
        .all(|v| v.unsigned_abs() <= norm && v.unsigned_abs() <= ((1_u64 << 40) * 142 / 100)));
    if norm < (1_u64 << 39) {
        return axes.map(|axis| normalize_small(axis, norm));
    }
    const HIGH_NUMERATOR: u64 = 1_u64 << 60;
    let high = HIGH_NUMERATOR / norm;
    let rem = HIGH_NUMERATOR - high * norm;
    let low = (rem << 20) / norm;
    let reciprocal = (high << 20) + low;
    let divisor = u128::from(norm);
    axes.map(|axis| {
        let a = u128::from(axis.unsigned_abs());
        let guess = (a * u128::from(reciprocal) + (1_u128 << 39)) >> 40;
        let remainder = (a << 40) + u128::from(norm / 2) - guess * divisor;
        // Exact correction (0, 1 or 2); no loop or division.
        let correction = u128::from(remainder >= divisor) + u128::from(remainder >= 2 * divisor);
        debug_assert!(remainder < 3 * divisor);
        let magnitude = (guess + correction) as i64;
        if axis < 0 {
            -magnitude
        } else {
            magnitude
        }
    })
}

fn normalize_small(axis: i64, norm: u64) -> i64 {
    let n = axis.unsigned_abs() << 20;
    let high = n / norm;
    let residual = (n - high * norm) << 20;
    let low = (residual + norm / 2) / norm;
    let magnitude = ((high << 20) + low) as i64;
    if axis < 0 {
        -magnitude
    } else {
        magnitude
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Original d240e0f restoring algorithm, deliberately kept independent of
    // optimized helpers. Only used as a host test oracle.
    fn legacy_sqrt(value: u128, steps: u32) -> u128 {
        let mut remainder = value;
        let mut root = 0_u128;
        let mut bit = 1_u128 << (2 * (steps - 1));
        for _ in 0..steps {
            let trial = root + bit;
            if remainder >= trial {
                remainder -= trial;
                root = (root >> 1) + bit;
            } else {
                root >>= 1;
            }
            bit >>= 2;
        }
        root
    }

    fn legacy_round(numerator: i128, denominator: i128) -> i128 {
        let quotient = numerator / denominator;
        let remainder = numerator % denominator;
        if remainder.unsigned_abs() * 2 >= denominator as u128 {
            quotient + if numerator < 0 { -1 } else { 1 }
        } else {
            quotient
        }
    }

    fn next(seed: &mut u64) -> u64 {
        // Xorshift64* with deterministic nonzero seed.
        *seed ^= *seed >> 12;
        *seed ^= *seed << 25;
        *seed ^= *seed >> 27;
        seed.wrapping_mul(2_685_821_657_736_338_717)
    }

    fn check_root(value: u128) {
        let actual = u128::from(sqrt_floor_q40(value));
        assert_eq!(actual, legacy_sqrt(value, 64), "sqrt({value})");
        assert!(actual * actual <= value && (actual + 1) * (actual + 1) > value);
        if value <= u128::from(u64::MAX) {
            assert_eq!(
                u128::from(sqrt_floor_u64(value as u64)),
                legacy_sqrt(value, 32)
            );
        }
    }

    #[test]
    fn exact_roots_at_powers_of_two_and_square_boundaries() {
        for bit in 0..84 {
            let n = 1_u128 << bit;
            for x in [n - 1, n, n + 1] {
                check_root(x);
            }
        }
        check_root(0);
        check_root((1_u128 << 84) - 1);
        // Stress bit-width transition, all 1024 possible low root digits,
        // squared values and immediate neighbors where correction matters.
        for base in [
            0_u128,
            1 << 10,
            (1 << 32) - (1 << 10),
            1 << 32,
            1 << 40,
            (1 << 42) - (1 << 10),
        ] {
            for m in 0..1024 {
                let r = base + m;
                let square = r * r;
                for n in [
                    square.saturating_sub(1),
                    square,
                    square + 1,
                    (r + 1) * (r + 1) - 1,
                ] {
                    check_root(n);
                }
            }
        }
    }

    #[test]
    fn exact_roots_across_randomized_full_admitted_domains() {
        let mut seed = 0x7ab5_5eed_43d2_79ab_u64;
        for i in 0..200_000 {
            let lo = next(&mut seed);
            let hi = next(&mut seed);
            let width = i % 84 + 1;
            let value = ((u128::from(hi) << 64) | u128::from(lo)) & ((1_u128 << width) - 1);
            check_root(value);
            let r = u128::from(next(&mut seed) & ((1_u64 << 42) - 1));
            let square = r * r;
            // Deliberately sample near perfect squares rather than only
            // uniform radicands (rare correction cases).
            for n in [square.saturating_sub(1), square, (r + 1) * (r + 1) - 1] {
                check_root(n);
            }
        }
    }

    #[test]
    fn series_division_matches_original_at_half_ties_and_limits() {
        for k in 1..=5_u64 {
            let d = i128::from(k) << 40;
            for q in [0, 1, 2, 3, 1023, 1024, (1_i128 << 40) / i128::from(k) - 1] {
                for r in [0, 1, d / 2 - 1, d / 2, d / 2 + 1, d - 1] {
                    for sign in [-1, 1] {
                        let n = sign * (q * d + r);
                        assert_eq!(i128::from(round_series_term(n, k)), legacy_round(n, d));
                    }
                }
            }
            let limit = (1_i128 << 81) - 1;
            for n in [-limit, -1, 0, 1, limit] {
                assert_eq!(i128::from(round_series_term(n, k)), legacy_round(n, d));
            }
        }
    }

    #[test]
    fn series_division_random_and_cancellation_domain() {
        let mut seed = 0x18b6_bf80_c072_ee5f_u64;
        for i in 0..200_000 {
            let lo = next(&mut seed);
            let hi = next(&mut seed);
            let width = i % 81 + 1;
            let n = (((i128::from(hi) << 64) | i128::from(lo)) & ((1_i128 << width) - 1))
                * if i % 2 == 0 { 1 } else { -1 };
            for k in 1..=5_u64 {
                assert_eq!(
                    i128::from(round_series_term(n, k)),
                    legacy_round(n, i128::from(k) << 40)
                );
            }
        }
    }

    #[test]
    fn shared_reciprocal_normalization_matches_wide_oracle() {
        let scale = 1_i128 << 40;
        let mut seed = 0xe7d2_a8b3_58d4_1239;
        let max_axis = ((1_u64 << 40) * 142 / 100) as i64;
        for i in 0..400_000 {
            // Include the small-denominator fallback and production domains.
            let norm = if i % 4 == 0 {
                1 + next(&mut seed) % ((1_u64 << 39) - 1)
            } else {
                (1_u64 << 39) + next(&mut seed) % ((1_u64 << 42) - (1_u64 << 39))
            };
            let limit = norm.min(max_axis as u64);
            let axes =
                core::array::from_fn(|_| (next(&mut seed) % (2 * limit + 1)) as i64 - limit as i64);
            let expected =
                axes.map(|axis| legacy_round(i128::from(axis) * scale, i128::from(norm)) as i64);
            assert_eq!(
                normalize_q40_components(axes, norm),
                expected,
                "norm={norm}, axes={axes:?}"
            );
        }
        // Independent fixtures covering correction 0, 1, 2 and both signs.
        // Quotient calculated by integer arithmetic in a separate Python oracle.
        for (axis, norm, expected) in [
            (247_559_453_086, 3_809_743_411_921, 71_446_936_920),
            (538_052_153_944, 1_160_599_852_766, 509_731_754_835),
            (1_519_258_485_547, 3_272_943_953_605, 510_379_155_322),
            (1, 2, 549_755_813_888),
            (1, 3, 366_503_875_925),
        ] {
            assert_eq!(
                normalize_q40_components([axis, -axis, 0], norm),
                [expected, -expected, 0]
            );
        }
        for norm in [
            (1_u64 << 39) - 1,
            1_u64 << 39,
            (1_u64 << 39) + 1,
            1_u64 << 40,
            (1_u64 << 42) - 1,
        ] {
            let axis = norm.min(max_axis as u64) as i64;
            let axes = [axis, -axis, 1];
            assert_eq!(
                normalize_q40_components(axes, norm),
                axes.map(|a| legacy_round(i128::from(a) * scale, i128::from(norm)) as i64)
            );
        }
    }

    #[test]
    fn normalization_odd_norm_rounding_boundary() {
        // N08: with norm = 2^40 + 1, 2^40 == -1 (mod norm).
        // axis = (norm + 1)/2 yields a remainder of floor(norm/2),
        // immediately below the half-unit. Rounding the half-norm up
        // instead of down produces an erroneous extra unit.
        let norm = (1_u64 << 40) + 1;
        let axis = norm.div_ceil(2) as i64;
        for a in [axis - 1, axis, axis + 1] {
            let axes = [a, -a, 0];
            assert_eq!(
                normalize_q40_components(axes, norm),
                axes.map(|v| legacy_round(i128::from(v) << 40, i128::from(norm)) as i64)
            );
        }
        assert_eq!(
            normalize_q40_components([axis, -axis, 0], norm),
            [1_i64 << 39, -(1_i64 << 39), 0]
        );
    }

    #[test]
    fn normalization_reciprocal_low_digit_boundary() {
        // N22: norm = S + 2^20, S = 2^40. S^2 mod norm is
        // norm - 2^20, so adding one to the high-digit remainder
        // incorrectly increments the low quotient digit. At axis=S/2
        // this makes the initial guess exceed the exact rounded quotient.
        let norm = (1_u64 << 40) + (1_u64 << 20);
        let axis = 1_i64 << 39;
        for n in [norm - 1, norm, norm + 1] {
            for a in [axis - 1, axis, axis + 1] {
                let axes = [a, -a, 0];
                assert_eq!(
                    normalize_q40_components(axes, n),
                    axes.map(|v| legacy_round(i128::from(v) << 40, i128::from(n)) as i64)
                );
            }
        }
        assert_eq!(
            normalize_q40_components([axis, -axis, 0], norm),
            [549_755_289_600, -549_755_289_600, 0]
        );
    }
}
