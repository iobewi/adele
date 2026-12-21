# PID design

## Compatibility

The stateless `Pd` evaluator remains unchanged: each rational term is truncated
toward zero, then summed as i64. The existing `balance-control` law and its
arming, sample dating, limits and fault handling remain qualified independently.
The new stateful controller is additive; no integral term is enabled on the
robot by default.

## PID-01 — Numerical contract for the stateful controller

### Inputs and gains

The caller supplies a signed i32 error in its own deviation units E (normally
target minus measurement), an optional externally supplied i32 error rate in
E/s, and actual elapsed time in microseconds (u32). Output units U are chosen
by the caller. Kp has units U/E, Ki U/(E*s), Kd U*s/E.
Each gain is the existing exact nonnegative rational n/d with
0 <= n <= i32::MAX and 1 <= d <= i32::MAX. Zero numerator disables its term
(P, PI, PD and PID are the corresponding combinations; all zero is valid).
The stateful controller accepts only positive elapsed time in a configurable
inclusive range; the full representational range is 1..=u32::MAX microseconds
(about 4295 s). This is a numerical domain, not permission to run a slow robot loop.

Keeping rational gains preserves all previously qualified settings; 1/i32::MAX
is representable exactly (about 4.66e-10). A single signed Q16.16 gain would
have spacing 1/65536 (about 1.53e-5), range below 32768, and would round a
gain of 1/1000000 to zero; Q1.31 cannot represent gains >=1. A custom fixed
point scaling per gain would add a scale and a different rounding contract.
The existing rational gain stores two i32 values (8 bytes), versus 4 bytes for
a single i32 fixed-point representation; the cost is integer division.
No assumption is made about division latency on a 32-bit target.

### Discretization and rounding

For each accepted sample, dt is an elapsed interval, not an absolute clock.
With T = 1_000_000 microseconds/s:

```text
P = trunc(kp.n * e / kp.d)
D_external = trunc(kd.n * rate / kd.d)
D_calculated = trunc(kd.n * (e - e_previous) * T / (kd.d * dt))
J_candidate = J_previous + ki.n * e * dt
I = trunc(J / (ki.d * T))
unsaturated = P + I + D
output = clamp(unsaturated, output_min, output_max)
```

All integer divisions truncate toward zero; no rounding of the computed
derivative is performed before applying Kd. J is a signed integral **output**
numerator, not the unbounded accumulated raw error. Holding J preserves
sub-unit integral increments exactly at fixed Ki, including cancellation
across a sign change. Right-endpoint rectangular integration means that the
current error is treated as constant over the supplied dt; different
partitions of a constant-error interval yield identical J absent limits.
The first valid cycle integrates its supplied interval, but its internally
calculated derivative is zero (no preceding sample); an external derivative
is valid on that first cycle. Reset clears J, preceding error and observations.
Every accepted cycle records the current error, even with D disabled or external.
A changing setpoint can cause derivative kick in calculated mode; a caller
can instead supply its chosen rate (for constant target, negative measured
rate). No extra derivative filter is imposed; optional filter design is
deferred because the appropriate bandwidth is plant-specific.

### Bounds and error behavior

Output and integral bounds are independently configurable closed i32 intervals
(min <= max); integral bounds must contain zero. Optional per-cycle effective
output limits must be a nonempty subinterval of the configured output limits.
They represent known actuator restrictions in the same U units, not an
actuator API. Unreported downstream limits cannot be compensated.

Using the entire i32 error/gain and u32 elapsed-time domains:
- P and external D products have magnitude < 2^62 (i64 is sufficient).
- Calculated derivative difference has magnitude < 2^32; its numerator is
  < 2^83, denominator positive and < 2^63. Use i128 before subtraction,
  multiplication and division.
- Integral denominator ki.d*T is < 2^51; bounded J magnitude < 2^82,
  increment magnitude < 2^94 and pre-clamp sum magnitude < 2^95.
- The sum of P, D and bounded I has magnitude < 2^84 (i128).
- Clamp integer thresholds to integral bounds before multiplying by the
  denominator; multiplying an unrestricted wide P+D-derived threshold by
  the integral denominator could overflow i128.
- Changing the integral denominator uses quotient/remainder decomposition:
  J' = trunc(J / old_d)*new_d + trunc((J % old_d)*new_d / old_d).
  Remainder product < 2^102, quotient product < 2^82. This avoids a
  potentially >128-bit direct multiplication and loses less than one unit
  of the new numerator, never a whole output unit.

Validate all public input/configuration before state updates; errors leave
state and observations unchanged. Arithmetic narrowing occurs only after
a proven bound or checked conversion. No float, allocation or unsafe code.

### Anti-windup

Clamp integral state itself to configured integral bounds. For positive
integration, cap the accepted candidate at the highest integral contribution
consistent with the effective output maximum, or the previous state if the
previous state already exceeds that threshold. For negative integration,
use the corresponding lower threshold and previous state. In both cases
the integral bounds also apply. This admits movement toward desaturation
even when P+D alone saturates and permits partial integration up to the
limit rather than discarding an entire crossing cycle. The thresholds are
in output units, converted into J only after limiting to integral bounds.
This is conservative at fractional boundaries; quantization is documented.
With zero Ki, J is zero and integration is disabled.

Pure integral clamping alone cannot respond to current P+D saturation.
Back-calculation requires a separate gain and time-discretization contract.
Conditional integration plus bounded state requires neither, limits
persistent windup, and supports per-cycle effective limits.

### Transactional gain adaptation

Validate all three candidate gains before changing anything. A gain-update
cycle first evaluates the old controller on the **same input** (including dt
and effective limits). Use its saturated output as the target and its updated
integral contribution as the reference. If Kp/Kd are unchanged, preserve
the old integral output contribution by rescaling J to the new Ki denominator.
If Kp or Kd changes and Ki is nonzero, set J to the old output target minus
the new P and D, limited by configured integral bounds. The transition cycle
does not integrate again; subsequent cycles use the new Ki.
When the old Ki is zero and Kp/Kd are unchanged, reactivation starts at zero.
When the new Ki is zero, clear J; no artificial bias may remain in P/PD.
Continuity is limited by integral bounds, disabled I, available output
authority, quantization and effective restrictions. A transition snapshot
will report the achieved result and old-output reference; perfect continuity
cannot be promised. Rate-of-change limits and stability of gain proposals
belong to the caller, not this crate.

### Observability and real-time constraints

Return a coherent per-cycle snapshot with active gains, error, dt, P/I/D,
unsaturated and saturated commands, integral state and anti-windup status,
and any transition reference. The controller does not log or allocate.
The implementation must use a fixed number of bounded integer operations;
the wide divisions and state size require measurement/compilation checks.
The nominal 416 Hz robot loop gives about 2.404 ms for the **whole loop**,
not a PID-only execution budget.

## Planned neural adaptation

The neural module is a future independent crate; it has no motor interface.
It observes IMU data, commanded motion, regulator state and their history,
and proposes Kp, Ki and Kd together rather than producing wheel commands.
The nominal balance loop remains sample-driven (initial target 416 Hz).
Adaptation will run at a lower, separately measured rate; for example every
16 fresh samples (approximately 26 Hz nominal). This rate is a design option,
not a qualified deadline.

Before adaptation is enabled, qualification must establish nominal gains
and a jointly validated operating region, rate limits, atomic coherent gain
updates, passive mode, watchdog and a qualified return to nominal gains on
invalid or stale proposals. Hardware inhibition remains independent of the
neural module and PID. Improvement over fixed gains must be demonstrated in
simulation and controlled bench experiments. Start with adaptation disabled.
