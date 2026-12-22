# attitude-estimator

Hardware-independent integer reduced-attitude estimator. It combines known
calibration, mounting, Q40 gyro propagation, acceleration reference scoring,
optional qualified acceleration compensation, complementary fusion and a
stateful lifecycle. Use `AttitudeEstimator` for the stateful interface and
`ControlEstimate` for the small pitch/rate projection. It does not estimate
absolute yaw, certify physical attitude or authorize motor operation. The
separate numerical primitives remain available for independent use.
See [design](../../docs/attitude-design.md) and [qualification](../../docs/attitude-qualification.md).

- Source specific force: three signed micro-g components, each within +/-16g.
- Source angular velocity: three signed millidegrees/s components, each within
  +/-2000 deg/s. Corrected vector-norm limits are checked after calibration and mounting.
- Source samples use a caller-provided monotonic microsecond timestamp and
  explicit independent accel/gyro acquisition status. Saturated, missing or
  invalid observations carry no numeric payload.
- Sensor-axis calibration (ATT-03) precedes mounting. Body coordinates:
  X forward, Y left, Z up at nominal upright; only proper signed permutations
  are valid. The same transform is used for specific force and gyro.
- An optional acceleration hint describes linear acceleration at the IMU
  point in the **body** frame, excluding gravity. A lever arm represents
  displacement from a caller-selected reference point to the IMU, not an
  additional correction applied to an already IMU-point hint.
- Hint time must match the sample time. Structural validity is not authorization
  for fusion; command-derived acceleration is not measured acceleration.
- SampleTime permits checked differences only. Timing, calibration and source
  rejection policies are deferred to their respective stages.

```rust
use attitude_estimator::{
    AccelerationAid, AngularVelocity, InertialSample, Measurement, Mounting,
    SampleTime, SignedAxis, SpecificForce,
};

let sample = InertialSample {
    sample_time: SampleTime::from_us(2404),
    specific_force: Measurement::Available(
        SpecificForce::from_ug([0, 0, 1_000_000]).unwrap(),
    ),
    angular_velocity: Measurement::Available(
        AngularVelocity::from_mdeg_s([0, 0, 0]).unwrap(),
    ),
    acceleration_aid: AccelerationAid::Absent,
};

// Example mounting, not a physical Adele mounting declaration.
let mounting = Mounting::new([
    SignedAxis::PosY,
    SignedAxis::NegX,
    SignedAxis::PosZ,
]).unwrap();
assert_eq!(
    mounting.sensor_to_body([10, 20, 30]).unwrap(),
    [20, -10, 30],
);
assert_eq!(sample.coherent_hint().unwrap(), None);
```

## Calibration (ATT-03)

Known parameters are validated value types (`AccelCalibration`,
`GyroCalibration`, `Calibration`); invalid values are rejected at
construction or in `with_*` modifications, never partially applied. Offsets:
accel +/-500,000 ug, gyro +/-20,000 mdeg/s; scales 900,000..=1,100,000 ppm;
`IDENTITY` is zero offsets and 1,000,000 ppm.

Per sensor axis: `corrected = round((raw - offset) * scale_ppm / 1_000_000)`,
nearest with ties away from zero, in i64. `Calibration::correct` works in the
sensor frame; `to_body` / `correct_and_mount` then apply the mounting.
Corrected domains: accel +/-20,000,000 ug per axis, gyro vector norm
<= 2,000,000 mdeg/s (`OutOfCorrectedDomain` otherwise). Missing, saturated
and invalid statuses are propagated; no value is substituted. A zero
accelerometer vector stays representable.

`Calibrator` estimates initial gyro offsets as the rounded mean of **source**
gyro rates (sensor frame), after `begin_gyro_bias` with an explicit
`ImmobilizationAssertion` and `Immobility::Maintained` on every sample. The
window is accepted on the first sample at least 2 s (real timestamps) after
the first; only the gyro offsets are then replaced, scales are unchanged. Any
violation rejects the window and keeps the previous parameters:

| Check | Measurement used | Limit |
| --- | --- | --- |
| Accelerometer norm | corrected (current accel calibration) | 1 g +/-0.05 g |
| Accelerometer range per axis | corrected | <= 30,000 ug |
| Gyro norm | scale-adjusted, offset not subtracted | <= 20,000 mdeg/s |
| Gyro range per axis | source | <= 1,000 mdeg/s |
| Estimated offset per axis | rounded mean of source rates | +/-20,000 mdeg/s |
| Interval | consecutive accepted timestamps | `CalibrationTiming`, default [1,000, 5,000] us, within [500, 10,000] |
| Samples | accepted | <= 4,001 |

Repeated or regressing timestamps, unavailable accel or gyro, interrupted
immobility, replaced parameters or `abort` reject the window. Gaps are not
bridged. `report()` exposes state, counts, real duration, extrema, estimate,
current parameters and the rejection reason.

Explicit `replace_calibration` installs the supplied validated parameters
and discards all previous session evidence, including timestamps, counts,
extrema and estimated offsets, even if the parameters are unchanged.
A collecting session becomes `Rejected(CalibrationReplaced)`; otherwise
the session becomes `Idle`. The timing configuration is retained.
A new explicit session is required to obtain another accepted estimate.

Physical limits: the assertion of immobility is a precondition, not a
measured fact; low gyro rates do not prove immobility (constant rotation or
steady motion can pass); constant acceleration is indistinguishable from tilt
or offset; one static pose cannot characterise accelerometer bias;
temperature effects and bias drift persist after calibration; this
calibration does not qualify a drift budget for future gyro-only operation.
There is no bias adaptation during motion.

## Apparent accelerometer reference (ATT-04)

`AccelReference::from_sample(&body_sample)` consumes the **corrected
body-frame** specific force. It is not a fused attitude and does not
use the gyro or the optional acceleration aid. All source-unavailable
statuses and corrected-domain errors are distinguished. Norm below
250,000 ug (including zero) rejects the reference entirely; a higher
norm can yield a geometric direction with zero norm score, never
authorization for correction or motor operation.

For a nonzero admitted vector, a common power-of-two scale lifts the
largest component into [2^39, 2^40). An exact floor integer square root
and nearest signed division produce a unit Q40 vector. The norm in ug is
rounded down separately. The public Q30 vector is a rounded projection
only, never an internal estimator state.

Pitch follows the documented positive nose-down convention:
`atan2(-u_x, sqrt(u_y*u_y + u_z*u_z))`, output mdeg. The implementation uses
24 CORDIC vectoring iterations with microdegree constants, nearest signed
shifts, and nearest mdeg rounding. Pitch is unavailable when the lateral
norm, computed as floor(sqrt(u_y^2 + u_z^2)) on the internal Q40
components, is strictly below 95,828,752,579 (= round(sin(5 degrees) *
2^40)); equality is nonsingular. The unit vector remains available.
This is the discrete Q40 decision, not an exact comparison on the
unquantized direction. Independent boundary testing observed differences
from the continuous predicate only within 0.523 Q40 LSB of its threshold.
A separate upper-hemisphere flag reports u_z > 0, not control validity.
For example, an inverted robot can have zero pitch.

`norm_score_q16()` returns a norm-only score: 65536 when the norm error
from 1g is <=0.05g, zero at >=0.15g, nearest linear interpolation between
these limits. It is not a probability or the innovation-gated
fusion score. An acceleration of 0.3g horizontally can still produce
a full norm score and a false pitch of about 16.7 degrees. Norm-preserving
translation can do likewise. ATT-06 separately implements optional
qualified compensation and innovation-based correction.

```rust
use attitude_estimator::{
    AccelReference, AccelerationAid, Calibration, InertialSample, Measurement,
    Mounting, SampleTime, SpecificForce,
};
// Example coherent caller-supplied InertialSample.
let sample = InertialSample {
    sample_time: SampleTime::from_us(2404),
    specific_force: Measurement::Available(
        SpecificForce::from_ug([0, 0, 1_000_000]).unwrap(),
    ),
    angular_velocity: Measurement::Missing,
    acceleration_aid: AccelerationAid::Absent,
};
let body = Calibration::IDENTITY.correct_and_mount(&sample, Mounting::IDENTITY);
if let Ok(reference) = AccelReference::from_sample(&body) {
    let apparent_up_q30 = reference.up().q30();
    let apparent_pitch_mdeg = reference.pitch_mdeg();
    let norm_score = reference.norm_score_q16();
    // These describe apparent gravity only, never permission to drive.
    let _ = (apparent_up_q30, apparent_pitch_mdeg, norm_score);
}
```

All intermediate magnitudes are bounded: physical square sum <=1.2e15;
scaled Q40 square sum <3*2^80; normalization numerator <2^80.
CORDIC gain <1.647; all vectoring intermediates fit i64. No target execution
time or physical attitude accuracy is claimed in ATT-04.

## Gyroscope propagation (ATT-05)

`UpDirection::predict(corrected_body_gyro, dt_us)` is a pure, transactional
numerical primitive. The input is an existing Q40 direction from a reference
or previous prediction and the current calibrated, mounted gyro status
(`Corrected<BodyAngularVelocity>`). It accepts actual elapsed intervals
500..=10,000 us (inclusive) and corrected gyro vector norms <=2,000,000
mdeg/s. An out-of-range interval or unavailable gyro returns a distinct
`PredictionError` without changing the input. The interval check takes
precedence when both inputs are invalid.

The caller supplies the actual interval using checked timestamp subtraction
and conversion before calling prediction. An arithmetic interval accepted
here is **not** a declaration of timing, freshness, hold-error budget or
controller eligibility. No state/history is stored and there is no
initialization window, fallback to accel, error-budget renewal or fusion.
The 60-second numerical qualification deliberately bypasses stateful gyro-only
episode limits; it is not permission for 60 seconds of control.

The current rate is held constant over the preceding interval. Each signed
displacement component is rounded nearest (ties away from zero) in Q40:

`d = round(rate_mdeg_s * dt_us * 19190098069 / 1000000000)`.

Apply exactly five terms of the exponential series for `A*v = -(d cross v)`.
Each term is rounded once using denominator `k*2^40` after the widened
cross product, then added to the Q40 sum. Normalize the resulting vector
using the floor integer square root of its squared Q40 norm and nearest
signed division. The Q30 projection is only for output, never reinjected.

Worst admitted rotation is 20 degrees per step; displacement norm <0.35,
pre-normalization component magnitude <1.42*2^40, square sum <2^83,
cross component <2^81, and normalization numerator <2^81. All fit the
wide integer domains. The output norm and component invariants are preserved.
A singular pitch does not invalidate the vector primitive; the integrated
supervisor refuses control without valid pitch/rate and geometry.

Independent host rotation oracles cover signed axes, mixed rates,
interval boundaries, jitter, singular and inverted geometry, 60-second
high-rate and slow-rate trajectories, and exact Q40 arithmetic.
The provisional entire-estimator target of 250 us on ESP32-S3 is not
qualified by host tests or embedded compilation alone. See the qualification
summary for the subsequent inert on-target measurements and their limits.

## Exact arithmetic optimization (ATT-05-OPT)

The numerical contract of ATT-04/05 is unchanged. The physical norm uses
`u64::isqrt` (floor). For wide squared Q40 norms below 2^84 (all admitted
callers below 2^83) the exact floor is recovered from a narrow integer
square root and one narrow residual quotient. For N>u64::MAX, write
N=a*2^20+b, r=floor(sqrt(a)), base=r*2^10. The residual N-base^2
fits u64; the actual floor root is base+m, 0<=m<1024. The quotient
q=floor(residual/(2*base)) is m or m+1, since base>=2^32 and
(m+1)^2<=2^20<2*base. Compare q^2 to residual-2*base*q and decrement
the candidate once if needed. No wide restoring loop or wide division is
required; the result is the same floor as the previous algorithm.
The small case N<=u64::MAX uses the narrow square root directly.

Each of the 15 series term divisions by k*2^40 (k=1..5) uses the identity
floor((abs(n)+k*2^39)/(k*2^40)) =
floor(floor((abs(n)+k*2^39)/2^40)/k), then restores the sign.
The one unsigned shift and narrow division preserve ties-away rounding
without an intervening rounding step. The three angular-increment and
three prediction-normalization wide divisions are unchanged; so are
the reference-normalization divisions.

Both optimized primitives are tested bit for bit against the former
restoring/division implementation on host, including boundaries, ties,
wide inputs and random values. This is a numerical-equivalence claim,
not a measured target-speed or worst-case execution-time guarantee.
CPU frequency, flash/cache behavior, IRAM placement and the 250 us
budget for the completed estimator require separate firmware/target
qualification. No change to public types, validity gates, thresholds,
fusion or supervision is made in this stage.

All production operations are bounded, integer-only, `no_std`, allocation-free
and hardware-independent. License: MIT.

## ATT-06 — Complementary fusion primitive

`FusionConfig::default()` uses a 500 ms time constant and disables
acceleration compensation. Validated time constants range from 100 ms to 5 s.
Call `UpDirection::predict` first, then `FusionConfig::assess` with that
direction, the coherent calibrated body sample and the same actual interval.
The assessment contains the reference (or explicit failure), hint disposition,
norm and chord-innovation Q16 scores, and their minimum raw score. The
3°/12° innovation boundaries are the fixed Q40 chord constants in the design.
No Euler angle or CORDIC computation is performed by fusion.

`assessment.correct(scheduled_score_q16)` caps the caller-scheduled effective
score by the raw score; raw score below 32768 gives zero correction regardless
of the schedule. A zero weight returns the predicted Q40 vector unchanged.
Otherwise the Q40 weight is rounded once as
`dt_us * effective_score_q16 * 2^24 / (tau_us + dt_us)`. The convex blend
uses the full signed widened numerator and one nearest, ties-away Q40 shift
per component, then exact floor-norm normalization. The normalization quotient
is split into two base-2^20 digits, preserving the remainder, and rounded
only at the end. This adds no 128-bit divisions to the fusion correction
path: the existing reference and prediction normalizations are unchanged.
All bounds fit the admitted domains; no change to physical or numerical
acceptance thresholds, public Q30 conversion, or gyro propagation.

Hint compensation is experimental and disabled by default. Explicit
`HintPolicy` selects which caller-qualified provenance is allowed; enabling
command-model aiding does not make commands measurements. An accepted hint
must describe acceleration at the IMU (not the axle), exclude gravity,
match sample timestamp exactly, and declare total vector uncertainty
<=20,000 ug. The caller must establish that bound independently, including
input quantization (both the specific force and hint, as applicable) and
all other relevant model, measurement and representation errors.
Subtract once in body coordinates with widened arithmetic; residual components
are bounded by +/-40,000,000 ug. No implicit lever-arm correction.
Absent/invalid/stale/unqualified hints fall back to uncompensated scoring
with explicit status. `HintStatus::Selected` means the hint passed provenance,
timestamp and declared uncertainty checks; it does not mean compensation
produced a usable observation or was applied to the attitude. A selected hint
may coexist with `reference() == Err(...)` (e.g. missing specific force) or
with zero correction weight. Supervisors must check the reference result,
confidence and lifecycle eligibility separately, never authorize correction
or motion from hint status alone. No unavailable residual fabricates a value.

For nonzero declared uncertainty e, norm deviation is increased by e plus
one ug to cover the physical integer square-root floor. The chord distance
is increased by ceil(2*e*2^40/floor(norm_ug)) + 17 Q40 LSB: for residual r
and true gravity vector g, the triangle inequality gives
|r/|r| - g/|g|| <= 2e/|r|. The 17 LSB allowance covers normalized vector
quantization and chord floor; the denominator is a lower bound. References
below 0.25g are unavailable, so no division by zero occurs. An exact hint
(e=0) follows the base integer predicates without additional uncertainty
allowance; use zero only when the residual is exact in the declared integer
domain (e.g. a synthetic oracle), not merely when model uncertainty is unknown
or omitted. This is a conservative
heuristic, not a probability or proof of a truthful hint.

ATT-06 is stateless: the caller must enforce exceptional-interval policy,
initialization, time integrity, continuous 50 ms recovery confirmation,
500 ms ramp, episode timeout and requalification, and control eligibility
in the stateful lifecycle/integration layers. Scheduling zero disables
correction; it does not authorize gyro-only motion. An arithmetic interval
admitted by this primitive does not authorize a motor update. The 250 us
full-estimator target at 416 Hz and 240 MHz is unchanged; target timing and
cache behavior require independent target measurements (see the
qualification summary). Reserve CPU/memory/scheduling headroom for the later neural
supervisor; no neural inference or PID integration is introduced here.

## ATT-07 — Stateful estimator

`AttitudeEstimator` owns calibration, mounting, numerical configuration and
the accepted Q40 state. It has no PID or motor dependency. Construction is
uninitialized; `begin_initialization` requires an explicit physical
immobilization assertion. Each `initialize_sample` must reaffirm it, and
a coherent window of at least 200 ms (at most 401 samples) is required.
The gyro norm must be <=2 deg/s, physical force norm within 0.05g, and
each force component range <=0.03g. Seed from the rounded arithmetic mean
of corrected body-frame force, never from one sample or an acceleration
hint. Rejected windows are discarded; explicit restart is required.
Clock regression latches a fault. `reset` discards estimate/timers and
keeps configuration, calibration and mounting. Replacing calibration
(including identical values) clears old data and requires explicit reset
and initialization. Reference readiness starts only on the accepted seed,
without retroactive confidence credit for the initialization window.

`update` uses the real interval since the last accepted sample. Default normal
range is 1..=5 ms, configurable within the 500..=10,000 us arithmetic
domain (normal max <=5 ms). Duplicate/short samples do not advance accepted
state, scores, estimate time or timers; a diagnostic last-observed timestamp
also detects regression following a short drop. An explicitly unavailable
gyro at a new timestamp is fatal, even if too soon. Hard gaps and unqualified
exceptional gaps latch Invalid. Exceptional gaps within the configured hard
limit require explicit qualified gyro/acceleration bounds and skip reference
construction; the integrated controller additionally enforces watchdog and timing.

A reference score <32768 or unavailable reference enters GyroOnly with
zero correction. The episode origin is the last accepted normal reference
before loss, and is retained through intermittent good samples. Confirmation
requires 50 ms of continuous accepted references from the first good sample.
At confirmation the Valid correction starts at zero; a time-based ceiling
increases by full Q16 scale in 500 ms (floor, capped immediately by raw
score). Requalification requires effective score >=32768 continuously
for 200 ms, measured from the first qualifying accepted estimate; only then
is the prior episode discarded. The original 500 ms deadline is checked
before every gyro-only update, including the sample that would confirm
recovery. During confirmed Valid recovery a spent episode may remain as a
diagnostic; a new loss before requalification must use its old deadline.
No automatic recovery from Invalid. Rejected updates retain the last accepted
direction, rate, confidence and timestamp for diagnostics; Invalid is never fresh.

`QualifiedGyroBounds` is an explicit assertion of bounded residual rate error
(<=2000 mdeg/s) and angular acceleration (mdeg/s²) over the operating domain.
With such a bound, the episode charges each admitted interval, conservatively
including the ramp until requalification: ceil(b*dt_us/1000) microdegrees,
ceil(A*dt_us²/(2e9)) microdegrees for hold error, and 1000 microdegrees
per prediction (N4 one-step numerical allocation). At >=1,100,000
microdegrees or >=500 ms, gyro-only propagation faults, whichever comes first.
This allocation is conditional, not a proof of absolute error or physical
safety. The per-step allocation can expire earlier than 500 ms at short
intervals. With no qualified bounds (the default), a time-bounded GyroOnly
diagnostic estimate may be published, but conditional continuation is
unavailable and exceptional intervals are rejected.

`snapshot` lazily extracts the public direction, pitch and projected gyro
rate from the accepted Q40 state, sharing one lateral norm and CORDIC; rate
uses a bounded signed 64-bit quotient and is not the derivative of the
accelerometer correction. A near-singular pitch is an explicit error, while
the vector is retained. The snapshot carries reference and hint status,
confidence, recovery progress and budget information, plus calibration and fault.
Freshness requires a usable lifecycle state and a caller-supplied now and
maximum age. Retained values after a fault describe the last accepted sample,
not the rejected observation. Reference readiness and conditional gyro-only
budget availability are **not** arming or driving authorization: ATT-08
must also check geometry, freshness, physical qualifications and controller
limits, and own the motor fault latch. No neural or motor code is executed
here. Final integrated timing and cold-cache behavior still require target
measurement; the 250 us budget is unchanged.

## ATT-07-OPT — Exact hot-path arithmetic and control projection

The real-time consumer should call `update` and then `control_estimate` once
for the accepted update. `ControlEstimate` exposes the same timestamp,
state/fault, Q30 geometry, hemisphere, fresh pitch/projected gyro rate
and conditional reference/budget flags as the full diagnostic snapshot.
No previous angle is reused and no update is skipped. It does not contain
calibration, raw gyro, confidence diagnostics or recovery counters;
`snapshot` remains available for diagnostics and `calibration()` for
configuration inspection. Both projections have the same freshness and
non-authorization contracts. Requesting both in one cycle incurs both
projections; include such work in the integrated timing assessment if used.
The lifecycle, thresholds, recovery policy and qualified error allocations
are unchanged in this optimization.

The angular increment uses the exact identity C=19*D+190098069,
D=1000000000, where C=19190098069. For a=abs(rate)*dt<=20e9,
round(a*C/D)=19*a+floor((a*190098069+D/2)/D).
The residual product fits u64; restore the sign once. No wide division.

For physical, predicted and blended normalization, the same exact rounded
Q40 quotient is computed with one shared reciprocal R=floor(2^80/norm)
when norm>=2^39. Two base-2^20 digits yield R using two u64 divisions and
retained remainder. For a=abs(axis)<=1.42*2^40 and a<=norm, the estimate
floor((a*R+2^39)/2^40) is at most two below
floor((a*2^40+floor(norm/2))/norm). Compare the exact widened residual
against norm and 2*norm to recover the exact quotient. Restore the sign;
all intermediates fit u128, and no wide division is needed. Small norms
outside the normal scaled domain use the previous exact two-digit
division per component. The physical and scaled integer square-root floors,
the fifth-order series, the Q40 state and all rounding contracts are unchanged.
Final microdegree-to-mdeg rounding uses a narrow signed quotient.

Target remeasurement must time update + fresh control projection, including
the same input conversion, numerical work, state checks and output geometry,
with identical scenarios and cache pressure. Also report update + full
snapshot as a diagnostic comparison. The 250 us budget is unchanged;
cold-start handling and actual integrated scheduling remain open gates.
No IRAM placement or target-specific API has been introduced in the crate.
