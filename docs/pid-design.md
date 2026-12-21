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

For each accepted sample, dt is the elapsed interval since the last **accepted**
sample, not since the last attempted call and not an absolute clock. The
caller owns the monotonic timestamps and commits its reference timestamp
only when the regulator accepts a cycle. A rejected call changes neither
the regulator state nor that reference; the next attempt must use the full
elapsed interval from the last accepted sample. If that interval exceeds
the configured maximum, reject it, then let the caller decide whether to
fault or explicitly reset and establish a new time origin. Never silently
clip dt, count a rejected interval twice, or invent a nominal interval.
The regulator validates dt but cannot independently verify a caller's clock.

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
After construction or reset, the caller must first establish a real time
origin. Do not call step until a positive, measured interval is available.
The first accepted step integrates that supplied interval, with internally
calculated derivative zero (no preceding accepted error). An external
derivative is valid on that step. Reset clears J, preceding error and
observations; it also requires the caller to re-establish its time origin.
In balance-control the first valid IMU sample continues to establish timing
and return zero; it is not a PID step. The next valid sample supplies the
elapsed interval and external measured rate. Existing arming, rejection
and fault-latching contracts remain unchanged.

Every accepted step records the current error, even with D disabled or
external. Computed error differentiation is an explicit opt-in generic
strategy; it is never selected implicitly or used to differentiate the
robot's setpoint. A changing setpoint can cause derivative kick in calculated
mode. The balance integration retains the external rate (for a constant
target, negative measured rate), with its existing feedback polarity.
No extra derivative filter is imposed; optional filter design is deferred
because the appropriate bandwidth is plant-specific.

Truncation toward zero is symmetric but its integral output has a dead band:
I is zero for -Dn < J < Dn, where Dn = ki.d*T. Exact fractional state is
retained inside this interval; it is not discarded or rounded on every step.

### Bounds and error behavior

Output and integral bounds are independently configurable closed i32 intervals
(min <= max); integral bounds must contain zero. For nonzero Ki, the exact
closed numerator bounds are J_min = I_min*Dn and J_max = I_max*Dn,
where Dn = ki.d*T. No fractional overshoot beyond these endpoints is allowed.
With zero Ki, J is always zero. Optional per-cycle effective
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
persistent windup, and supports per-cycle effective limits. If effective
limits tighten and the existing integral contribution is already outside
the newly permitted output region, this policy holds an outward-moving
integral instead of forcibly resetting it. Inward-moving error can unwind
it. This intentional limitation avoids treating actuator saturation as an
integrator reset. Immediate integral tracking or back-calculation on limit
changes would be a separate explicit strategy; it is not implied by the
conditional-integration contract.

### Transactional gain adaptation

Validate all three candidate gains and all other step inputs before changing
anything. Evaluate the old controller on the **same input** (including dt
and effective limits) in temporary state, integrating at most once using
old Ki and the old anti-windup policy. Compute new P and D for the same
sample and the same prior accepted error, before committing any update.
The transition does not integrate a second time; future steps use new Ki.

**Default: preserve integral contribution.** If both old and new Ki are
nonzero, rescale the accepted old integral numerator to the new Ki
denominator using the quotient/remainder rule above. The whole integral
output stays identical, even if Kp, Ki or Kd changes or either command
saturates. No output-tracking correction is added. A changed denominator
can discard less than one unit of the new numerator per update; do not
promise lossless fractions across repeated denominator changes. If new Ki
is zero, clear J. If old Ki is zero and new Ki is nonzero, start from zero,
including when Kp/Kd change simultaneously. Repeated gain changes alone
cannot create integral bias (apart from bounded fractional truncation
toward zero when rescaling); normal error integration still applies.
This default is the only transition policy to be used by a neural gain
supervisor.

**Explicit optional policy: track unsaturated output.** A separate caller
choice may request bumpless tracking, never implicitly. Only if both Ki
values are nonzero, the old unsaturated output lies inside the effective
closed output interval, and the new provisional unsaturated output with
preserved integral also lies inside that interval, may tracking be attempted.
If Kp/Kd are unchanged, or the provisional output already equals the old
output, preserve the rescaled integral unchanged. Otherwise compute
I_track = old_unsaturated - P_new - D_new in i128. Only if I_track is within
the configured integral bounds may J be set to I_track*new_Dn, where
new_Dn = new_ki.d*T. This makes the new output equal the old unsaturated
output exactly; it may replace fractional state and inject an intentional
integral offset. If any condition fails, use the default preservation
policy, not a clipped tracking offset. In particular never track a
clamped old output, or compensate a newly saturated provisional output.
Disabling or re-enabling Ki takes precedence over tracking.
Repeated explicit tracking can introduce a persistent offset even in the
unsaturated region; it is not permitted for automatic gain adaptation.

For example, with output limits [-400,400], old P=1000, old I=D=0,
new P=100 and nonzero Ki on both sides, the old command is 400 and the
new command must be 100 with J=0 under either policy. The prohibited
tracking rule would set I=300. With unsaturated old P=100, new P=60,
old I=D=0 and integral bounds including 40, default preservation yields
60, whereas explicit tracking may yield 100 with I=40. These examples
compare the gain transition after the old cycle's normal integral update.

A transition snapshot reports the old unsaturated and saturated commands,
the new command, requested/applied policy or fallback, and any tracking
offset separately from the normal error-integration contribution. Commit
new gains, state, preceding error and observations atomically on success.
Invalid inputs leave everything unchanged. The caller must enforce
gain-rate limits, jointly validated gain bounds and output supervision;
perfect continuity and closed-loop stability are not guaranteed.

### Observability and real-time constraints

Return a coherent per-cycle snapshot with active gains, error, dt, P/I/D,
unsaturated and saturated commands, integral state and anti-windup status,
and any transition reference. The controller does not log or allocate.
The implementation must use a fixed number of bounded integer operations;
the wide divisions and state size require measurement/compilation checks.
Retain i128 for the full-domain reference implementation: an integral
increment can require 94 bits. A validated reduced-domain i64 specialization
may be considered only after measured need, with bit-for-bit equivalence
to the reference over its declared domain; it cannot replace the generic
full-domain contract. No claim is made about worst-case execution time
from host tests or code size. PID-02 exit requires a successful ESP32-S3
Xtensa compile in debug and release (with core rebuild if needed), in
addition to RISC-V and host checks. Later latency and memory qualification
must distinguish measured results from estimates.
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
