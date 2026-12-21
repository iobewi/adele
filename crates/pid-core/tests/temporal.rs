use pid_core::{Derivative, Gain, Gains, Limits, Pid, PidConfig, PidError, Sample};

fn pid() -> Pid {
    Pid::new(PidConfig {
        gains: Gains {
            kp: Gain::new(0, 1),
            ki: Gain::new(7, 11),
            kd: Gain::new(0, 1),
        },
        output_limits: Limits::new(i32::MIN, i32::MAX),
        integral_limits: Limits::new(i32::MIN, i32::MAX),
        min_dt_us: 1,
        max_dt_us: 100_000,
    })
    .unwrap()
}

fn step(error: i32, elapsed_us: u32) -> Sample {
    Sample {
        error,
        elapsed_us,
        derivative: Derivative::External(0),
    }
}

#[test]
fn irregular_intervals_match_exact_rectangle_oracle() {
    let mut controller = pid();
    let mut sum = 0_i128;
    for n in 0..120_000 {
        let dt = 1 + (n * 7919) % 100_000;
        let error = (n % 23) as i32 - 11;
        sum += i128::from(error) * i128::from(dt);
        let snap = controller.step(step(error, dt)).unwrap();
        assert_eq!(snap.integral_numerator, 7 * sum);
        assert_eq!(i128::from(snap.i), 7 * sum / 11_000_000);
    }
}

#[test]
fn equivalent_partitions_and_rejection_keep_fractional_state() {
    for error in [-19, -1, 0, 1, 19] {
        let mut single = pid();
        let mut split = pid();
        for _ in 0..100 {
            single.step(step(error, 10_000)).unwrap();
            split.step(step(error, 2404)).unwrap();
            let saved = split.clone();
            assert_eq!(split.step(step(200, 0)), Err(PidError::InvalidInterval));
            assert_eq!(
                split.step(step(200, 100_001)),
                Err(PidError::InvalidInterval)
            );
            assert_eq!(split, saved);
            split.step(step(error, 7596)).unwrap();
        }
        let a = single.last_snapshot().unwrap();
        let b = split.last_snapshot().unwrap();
        assert_eq!(a.integral_numerator, b.integral_numerator);
        assert_eq!(a.i, b.i);
        split.reset();
        assert_eq!(split.last_snapshot(), None);
        let a = split.step(step(error, 1)).unwrap();
        assert_eq!(a.integral_numerator, i128::from(error) * 7);
    }
}
