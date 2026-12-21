//! Executable bounds for the PID-01 design; not implementation-conformance tests.

#[test]
fn full_input_domain_fits_documented_intermediates() {
    let magnitude = -(i128::from(i32::MIN));
    let gain = i128::from(i32::MAX);
    let elapsed = i128::from(u32::MAX);
    let delta = i128::from(i32::MAX) - i128::from(i32::MIN);
    let denominator = gain * 1_000_000;
    let direct = magnitude * gain;
    let derivative = delta * gain * 1_000_000;
    let integral = magnitude * denominator;
    let increment = direct * elapsed;
    assert!(direct < 1_i128 << 62);
    assert!(derivative < 1_i128 << 83);
    assert!(gain * elapsed < 1_i128 << 63);
    assert!(denominator < 1_i128 << 51);
    assert!(integral < 1_i128 << 82);
    assert!(increment < 1_i128 << 94);
    assert!(integral + increment < 1_i128 << 95);
    assert!(direct + derivative + magnitude < 1_i128 << 84);
    assert!(denominator * denominator < 1_i128 << 102);
    assert!(magnitude * denominator < 1_i128 << 82);
}

#[test]
fn exact_fractional_rectangular_accumulation_contract() {
    let denominator = 7_i128 * 1_000_000;
    for error in [-3_i128, -1, 0, 1, 3] {
        let single = 11 * error * 200_000;
        let partitioned: i128 = [1_000, 2_404, 96_596, 100_000]
            .iter()
            .map(|&dt| 11 * error * dt)
            .sum();
        assert_eq!(single, partitioned);
        assert_eq!(single / denominator, partitioned / denominator);
    }
}

#[test]
fn denominator_rescaling_preserves_whole_output() {
    for old in [1_i128, 7, 1_000_000, 2_147_483_647_000_000] {
        for new in [1_i128, 11, 1_000_000, 2_147_483_647_000_000] {
            for whole in [
                i128::from(i32::MIN) + 1,
                -1,
                0,
                1,
                i128::from(i32::MAX) - 1,
            ] {
                for fraction in [0, old - 1, 1 - old] {
                    let j = whole * old + fraction;
                    let mapped = (j / old) * new + (j % old) * new / old;
                    assert_eq!(j / old, mapped / new);
                }
            }
        }
    }
}
