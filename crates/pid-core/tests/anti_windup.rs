use pid_core::{Derivative, Gain, Gains, Limits, Pid, PidConfig, Sample};

#[test]
fn integral_limits_and_conditional_integration_against_discrete_oracle() {
    // All candidate increments are small integer multiples of one output unit.
    // Enumerate the progressively reachable integral values independently,
    // stopping at the first prohibited outward increment.
    for sign in [-1, 1] {
        let mut pid = Pid::new(PidConfig {
            gains: Gains {
                kp: Gain::new(2, 1),
                ki: Gain::new(1, 1),
                kd: Gain::new(0, 1),
            },
            output_limits: Limits::new(-19, 13),
            integral_limits: Limits::new(-9, 7),
            min_dt_us: 1,
            max_dt_us: 1_000_000,
        })
        .unwrap();
        let mut i = 0_i32;
        for n in 0..400 {
            let error: i32 = sign * ((n * 11) % 13 - 6);
            let limits = if n % 5 == 0 {
                Limits::new(-3, 5)
            } else {
                Limits::new(-19, 13)
            };
            let p = 2 * error;
            let direction = error.signum();
            for _ in 0..error.abs() {
                let next = i + direction;
                if !(-9..=7).contains(&next) {
                    break;
                }
                if (direction > 0 && p + next > limits.max)
                    || (direction < 0 && p + next < limits.min)
                {
                    break;
                }
                i = next;
            }
            let snap = pid
                .step_with_limits(
                    Sample {
                        error,
                        elapsed_us: 1_000_000,
                        derivative: Derivative::External(0),
                    },
                    limits,
                )
                .unwrap();
            assert_eq!(snap.i, i);
            assert_eq!(snap.integral_numerator, i128::from(i) * 1_000_000);
            assert_eq!(snap.output, (p + i).clamp(limits.min, limits.max));
        }
    }
}

#[test]
fn fractional_crossings_stop_at_exact_bound() {
    let mut pid = Pid::new(PidConfig {
        gains: Gains {
            kp: Gain::new(0, 1),
            ki: Gain::new(3, 1),
            kd: Gain::new(0, 1),
        },
        output_limits: Limits::new(-1, 2),
        integral_limits: Limits::new(-20, 20),
        min_dt_us: 1,
        max_dt_us: 1_000_000,
    })
    .unwrap();
    let sample = Sample {
        error: 1,
        elapsed_us: 250_000,
        derivative: Derivative::External(0),
    };
    for _ in 0..3 {
        pid.step(sample).unwrap();
    }
    assert_eq!(pid.last_snapshot().unwrap().integral_numerator, 2_000_000);
    for _ in 0..5 {
        pid.step(Sample {
            error: -1,
            ..sample
        })
        .unwrap();
    }
    let snap = pid.last_snapshot().unwrap();
    assert_eq!(snap.integral_numerator, -1_000_000);
    assert_eq!(snap.output, -1);
}
