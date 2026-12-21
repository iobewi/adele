# PID design

## Implemented foundation

`pid-core` is a hardware-independent, allocation-free, integer-only `no_std` crate.
It has no dependencies and forbids unsafe code. It currently implements a
stateless `Pd` evaluator:

```text
P = trunc(kp.numerator * deviation / kp.denominator)
D = trunc(kd.numerator * deviation_rate / kd.denominator)
result = P + D
```

All gains are non-negative rational numbers with a positive denominator.
Each product and the sum use signed 64-bit arithmetic; rounding is toward zero
per term. Zero derivative gain selects P-only evaluation. The caller supplies
the derivative, chooses consistent units and applies polarity and limits.
No integral state or dynamic gain changes are implemented yet.

`balance-control` supplies pitch (mdeg) and measured pitch rate (mdeg/s),
applies the existing feedback polarity, clamps the signed wheel-speed setpoint
and retains all existing arming, sample checks and fault behavior. It re-exports
`Gain` for source compatibility. Moving the mathematics must not change the PD
control law.

## Planned full PID

The next stage must specify and qualify the stateful regulator independently
from the robot before integrating it:

- P, PI, PD and PID modes with explicit gain and unit conventions.
- Actual elapsed time rather than assuming a perfect fixed sample period.
- A precisely specified integral discretization, fractional accumulation,
  anti-windup for actuator saturation, reset and overflow behavior.
- Externally supplied derivative (e.g. measured rate with the appropriate
  polarity); no implicit derivative of a changing setpoint.
- Explicit output limits and a defined, tested policy for changing gains
  without discontinuous output or hidden integral windup.
- Independent arithmetic/state tests in debug and release, plus embedded
  target and execution-budget checks.

The first integration uses static, qualified gains. A P/PD foundation is not
evidence of physical stability, and PI/PID implementation is a separate task.

## Planned neural adaptation

The neural module is a future independent crate; it has no motor interface.
It observes IMU data, commanded motion, regulator state and their history.
It proposes Kp, Ki and Kd together rather than producing wheel commands.

The nominal balance loop remains sample-driven (initial target 416 Hz).
Adaptation will run at a lower, separately measured rate; for example every
16 fresh samples (approximately 26 Hz nominal). This rate is a design option,
not a qualified deadline.

Before adaptation is enabled, qualification must establish:

- Nominal gains and a jointly validated operating region for candidate gains;
  individual bounds alone cannot guarantee closed-loop stability.
- Rate limits, coherent gain-set updates at control-cycle boundaries and
  defined integral-state behavior when gains change.
- Disabled/passive mode, watchdog and a qualified return to the nominal
  regulator on invalid or stale proposals; hardware inhibition remains
  independent of the neural module and PID.
- Demonstrable closed-loop improvement over fixed gains in simulation and
  controlled bench experiments.

Start with adaptation disabled. Observation-only training has no influence on
the regulator; incremental authority is a later experimental decision.
