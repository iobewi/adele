use pid_core::{Derivative, Gain, Gains, Limits, Pid, PidConfig, PidError, Sample};

#[test]
fn derivative_oracle_across_extremes_intervals_and_source_switches() {
    let errors = [i32::MIN, -9, -1, 0, 1, 9, i32::MAX];
    let gains = [Gain::new(0, 1), Gain::new(3, 7), Gain::new(i32::MAX, 1)];
    for kd in gains {
        for before in errors {
            for after in errors {
                for elapsed_us in [1, 17, 2404, u32::MAX] {
                    let mut pid = Pid::new(PidConfig {
                        gains: Gains {
                            kp: Gain::new(0, 1),
                            ki: Gain::new(0, 1),
                            kd,
                        },
                        output_limits: Limits::new(i32::MIN, i32::MAX),
                        integral_limits: Limits::new(0, 0),
                        min_dt_us: 1,
                        max_dt_us: u32::MAX,
                    })
                    .unwrap();
                    let first = Sample {
                        error: before,
                        elapsed_us,
                        derivative: Derivative::Calculated,
                    };
                    assert_eq!(pid.step(first).unwrap().d, 0);
                    let external = Sample {
                        derivative: Derivative::External(after),
                        ..first
                    };
                    let exp = i128::from(kd.numerator) * i128::from(after)
                        / i128::from(kd.denominator);
                    assert_eq!(pid.step(external).unwrap().d, exp);
                    let rejected = Sample {
                        error: 77,
                        elapsed_us: 0,
                        derivative: Derivative::Calculated,
                    };
                    assert_eq!(pid.step(rejected), Err(PidError::InvalidInterval));
                    let current = Sample {
                        error: after,
                        ..first
                    };
                    let expected = (i128::from(after) - i128::from(before))
                        * i128::from(kd.numerator)
                        * 1_000_000
                        / (i128::from(kd.denominator) * i128::from(elapsed_us));
                    assert_eq!(pid.step(current).unwrap().d, expected);
                    pid.reset();
                    assert_eq!(pid.step(current).unwrap().d, 0);
                }
            }
        }
    }
}
