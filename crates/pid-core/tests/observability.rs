use core::mem::size_of;
use pid_core::{Derivative, Gain, Gains, Limits, Pid, PidConfig, Sample, Snapshot, Transition};

#[test]
fn snapshot_is_coherent_and_footprint_is_bounded() {
    // Measured on the host. This is a conservative layout regression guard,
    // not a target ABI or execution-time measurement.
    assert!(size_of::<Pid>() <= 512);
    assert!(size_of::<Snapshot>() <= 384);
    assert!(size_of::<Transition>() <= 192);
    println!(
        "host size: Pid={}, Snapshot={}, Transition={}",
        size_of::<Pid>(),
        size_of::<Snapshot>(),
        size_of::<Transition>()
    );
    let limits = Limits::new(-8, 10);
    let initial = Gains {
        kp: Gain::new(1, 1),
        ki: Gain::new(1, 1),
        kd: Gain::new(1, 1),
    };
    let mut pid = Pid::new(PidConfig {
        gains: initial,
        output_limits: limits,
        integral_limits: Limits::new(-30, 30),
        min_dt_us: 1,
        max_dt_us: 1_000_000,
    })
    .unwrap();
    let effective = Limits::new(-3, 5);
    let input = Sample {
        error: 4,
        derivative: Derivative::External(2),
        elapsed_us: 1_000_000,
    };
    let snap = pid.step_with_limits(input, effective).unwrap();
    assert_eq!(snap.gains, initial);
    assert_eq!(snap.sample, input);
    assert_eq!(snap.effective_limits, effective);
    assert_eq!(
        snap.unsaturated,
        i128::from(snap.p) + i128::from(snap.i) + snap.d
    );
    assert_eq!(snap.output, 5);
    assert!(snap.saturated);
    assert!(snap.anti_windup_active);
    assert!(!snap.integral_clamped);
    assert_eq!(snap.i, 0);
    assert_eq!(snap.transition, None);
    assert_eq!(pid.last_snapshot(), Some(&snap));
    let new = Gains {
        kp: Gain::new(0, 1),
        ..initial
    };
    let changed = pid.update_gains(new, input, effective).unwrap();
    assert_eq!(changed.gains, new);
    assert_eq!(changed.sample, input);
    assert_eq!(changed.output, 2);
    assert!(!changed.saturated);
    assert!(changed.anti_windup_active);
    assert_eq!(changed.transition.unwrap().old_output, 5);
    assert_eq!(pid.last_snapshot(), Some(&changed));
    pid.reset();
    assert_eq!(pid.last_snapshot(), None);
}
