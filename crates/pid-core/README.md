# pid-core

Hardware-independent integer P, PI, PD and PID control in Rust. No standard
library, allocation, unsafe code or external dependencies. The legacy
stateless `Pd` evaluator remains available with its original semantics.

## Configuration and cycle

Choose consistent signed error units E, rate E/s and output units U.
Gains are exact non-negative rationals: Kp in U/E, Ki in U/(E*s), Kd in U*s/E.
Zero numerators disable terms. The following gains are illustrative only,
not physical tuning recommendations.

| Mode | Kp | Ki | Kd |
| --- | --- | --- | --- |
| P | 2/1 | 0/1 | 0/1 |
| PI | 2/1 | 1/10 | 0/1 |
| PD | 2/1 | 0/1 | 1/20 |
| PID | 2/1 | 1/10 | 1/20 |

```rust
use pid_core::{Derivative, Gain, Gains, Limits, Pid, PidConfig, Sample};

let config = PidConfig {
    gains: Gains {
        kp: Gain::new(2, 1),
        ki: Gain::new(1, 10),
        kd: Gain::new(1, 20),
    },
    output_limits: Limits::new(-100, 100),
    integral_limits: Limits::new(-30, 30),
    min_dt_us: 1_000,
    max_dt_us: 10_000,
};
let mut pid = Pid::new(config)?;

// The caller already established a time origin and measured this interval.
let sample = Sample {
    error: 10,
    elapsed_us: 2_400,
    derivative: Derivative::External(-5),
};
let observation = pid.step(sample)?;
# Ok::<(), pid_core::PidError>(())
```

With a changing setpoint, choose the derivative convention deliberately.
`Derivative::Calculated` uses the error difference and actual dt, and is zero
on the first accepted step after reset. `External(rate)` uses the provided
signed error rate. No derivative filter is implied.

Advance the caller's timestamp only on success. Rejected calls do not
alter state; do not silently reuse a nominal dt. Following reset, establish
a fresh time origin before the next step. `step_with_limits` accepts an
effective output subinterval for known external limits. Unreported actuator
restrictions cannot be compensated.

## Adaptation of gains

`update_gains(new_gains, sample, effective_limits)` integrates the sample once
with the old gains, and returns a command with the new gains, preserving the
integral contribution. Use it **instead of** `step` for that sample, not in
addition to it. Disabling Ki clears the integral; re-enabling starts at zero.

```rust
# use pid_core::{Derivative, Gain, Gains, Limits, Pid, PidConfig, Sample};
# let config = PidConfig {
#     gains: Gains { kp: Gain::new(2, 1), ki: Gain::new(1, 10), kd: Gain::new(1, 20) },
#     output_limits: Limits::new(-100, 100), integral_limits: Limits::new(-30, 30),
#     min_dt_us: 1000, max_dt_us: 10000,
# };
# let mut pid = Pid::new(config)?;
# let sample = Sample { error: 10, elapsed_us: 2400, derivative: Derivative::External(-5) };
let proposed = Gains {
    kp: Gain::new(3, 1),
    ..pid.config().gains
};
let transition = pid.update_gains(proposed, sample, config.output_limits)?;
# Ok::<(), pid_core::PidError>(())
```

The supervisor must independently validate gain ranges, rate of change and
physical stability. This interface cannot guarantee closed-loop stability.
`update_gains_bumpless` explicitly requests unsaturated-output tracking and
may introduce a deliberate integral offset; never use it for automatic
adaptation. Inspect `Snapshot::transition` for the requested policy, actual
outcome and tracking adjustment. The integral limiting flags describe normal
old-gain integration during a transition, while saturation describes the new
output. `last_snapshot` provides the last accepted observation without
allocation; reset clears it.

Wide arithmetic preserves the full numerical input domains, but execution
time on the target is to be measured. See [numerical design](../../docs/pid-design.md)
for exact rounding, anti-windup, bounds and error behavior.
