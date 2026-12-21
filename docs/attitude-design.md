# ATT-01 — Attitude estimation design

Status: PROPOSED — maintainer review required; no production implementation.
Scope: ATT-01 only. All limits and acceptance criteria below are prospective;
they are not measured results or hardware certification.

## 1. Requirements and architecture

The estimator is a reusable, allocation-free, integer-only, `no_std` Rust
library, with forbidden unsafe code and no hardware or PID dependencies.
It consumes coherent six-axis samples, not LSM6DS33 registers. The driver
owns acquisition, full-scale conversion, saturation flags and timestamps.
The balance controller owns motor polarity, arming, fault latching, PID gains,
output limits and the decision whether an attitude is acceptable for motion.

Reference: 416 Hz (approximately 2404 us per sample), not a built-in clock.
Existing `balance-control::Attitude` contains angle_mdeg, gyro_mdeg_s and
sample_us. Its PID already uses an external derivative. Keep the existing
PD/PID law, configuration, sign, first-cycle and reset contracts. ATT-08 must
introduce an explicit validated-estimate path without silently changing
legacy callers; legacy trusted-input APIs must be clearly distinguished.
The new path must refuse arming on invalid, degraded, stale or uninitialized
estimates and latch a controller fault if such an estimate arrives while armed.
No motor enable, flash or motor trial in ATT-00.

## 2. Algorithm choice

| Approach | Translation and bias | Cost/state | Integer and variable interval suitability |
| --- | --- | --- | --- |
| Scalar complementary | Translation corrupts gravity reference; fixed calibrated gyro bias; fails under coupled rotations | Very low; one angle | Excellent; dt-dependent gain required |
| Vector complementary | Same fundamental observability limit; confidence-gated gravity reference; calibrated bias | Low; 3-vector, cross products, normalization | Good; bounded arithmetic, actual dt |
| Mahony nonlinear complementary | Innovation on SO(3), optional integral bias estimation; dynamic acceleration can corrupt both correction and bias | Moderate; attitude and possibly bias integrator | Feasible fixed point; actual dt; integral windup and observability must be qualified |
| Madgwick | Quaternion gradient correction; translation can corrupt reference; bias treatment depends on variant | Moderate; quaternion, gradient and normalization | Feasible but more scaling/normalization cases; actual dt |
| Kalman/EKF | Explicit uncertainty and bias model, but unobserved translation/yaw cannot be recovered just by a filter | Larger state/covariance; matrix operations and conditioning | Higher implementation and verification cost; time-varying transition/noise |

A scalar model only works for strictly planar rotation. A gyropode can yaw,
roll and encounter slopes; body-axis angular velocity is not generally Euler
pitch rate. Euler-state integration has singularities; quaternion state adds
an unobservable yaw and normalization complexity without a required yaw output.
Use a three-component unit vector representing the inertial **up** direction
in body coordinates. This is a reduced-attitude complementary observer,
not full SO(3) orientation, and not a claim to implement Mahony verbatim.
It exactly represents the observable two rotational degrees of freedom under
the gravity-only reference assumption. All gyro axes contribute to propagation.

No online adaptive gyro bias in ATT-00. A future observer would need an
independent reference or a defensible bias observability and gating argument.
References: Mahony, Hamel & Pflimlin, IEEE TAC 53(5), 2008,
DOI 10.1109/TAC.2008.923738; Madgwick, *An efficient orientation filter for
inertial and inertial/magnetic sensor arrays*, 2010,
https://x-io.co.uk/downloads/madgwick_internal_report.pdf.

## 3. Frames and signs

Right-handed body frame B: +X forward, +Y left, +Z upward when nominally upright.
Sensor frame S: right-handed as declared by its driver. A mounting transform
is one of 24 proper signed permutations (determinant +1); reject reflections,
duplicate axes and invalid indices. Transform both specific force and angular
velocity; apply sensor-axis calibration before mounting. General misalignment
matrices and thermal models are deferred, not silently approximated by a
mounting permutation. Optional known positive diagonal scale and offset only.

Reference frame has arbitrary horizontal heading; only upward vertical matters.
Let u = R_B^T e_z, where R maps body coordinates to reference coordinates.
Specific force f_B = R_B^T(a_world - g_world); g_world points downward.
At rest upright f_B = (0,0,+g). Therefore normalized specific force is an
up-direction observation only when linear acceleration is negligible.

Pitch theta = atan2(-u_x, sqrt(u_y^2 + u_z^2)), range [-90,+90] degrees.
Positive right-hand rotation about +Y causes positive pitch (nose down).
For pure pitch, u=(-sin(theta),0,cos(theta)). The projected gyro rate is
theta_dot = (omega_y*u_z - omega_z*u_y) / sqrt(u_y^2+u_z^2).
It agrees with the existing external derivative on planar motion and does
not differentiate the filtered angle. It represents the gyro-predicted
kinematic rate, not the derivative of the accelerometer correction.
Do not present it as valid when sqrt(u_y^2+u_z^2) < sin(5 degrees).
Expose the vector even when pitch extraction is singular. Pitch alone cannot
distinguish upright from inverted: ATT-08 must require the upright hemisphere
and an explicitly configured lateral tilt envelope before arming or driving.
The physical mapping of body signs and motor_sign remains to be verified
on hardware; do not infer it from mathematical conventions.

## 4. Representation and numeric contracts

Use physical integer units at the generic API. Raw sensor codes plus scale
would duplicate hardware-specific range and conversion logic; the driver can
convert to ug and mdeg/s using documented rational scaling. Preserve conversion
rounding (nearest, ties away from zero); saturation is explicit, never inferred
from one universal raw ADC limit. Calibrated and source flags are distinct.

| Quantity | Format | Accepted domain / behavior |
| --- | --- | --- |
| Input specific force, each axis | i32, micro-g | [-16,000,000,+16,000,000]; explicit saturation/missing flags |
| Input angular velocity, each axis | i32, mdeg/s | [-2,000,000,+2,000,000]; explicit saturation/missing flags |
| Corrected acceleration | i32 ug | axis magnitude <=20,000,000; otherwise reject observation |
| Corrected gyro | i32 mdeg/s | corrected vector norm <=2,000,000; otherwise reject propagation |
| Calibration scale | positive i32 ppm | inclusive 900,000..1,100,000 per axis |
| Offset | i32 physical units | accel +/-500,000 ug, gyro +/-20,000 mdeg/s |
| Timestamps | u64 us monotonic | checked subtraction, never wrap; reset on clock restart |
| dt | u32 us | configurable within [500,10,000]; reference configuration [1,000,5,000] |
| Up vector and increments | signed Q30 (1 = 2^30) | canonical normalized vector; up vector per-axis within [-1,+1]; d norm <=0.35 |
| Intermediate products | i64/u64 | explicit proven bounds and checked conversion |
| Fusion confidence and gain | unsigned Q16 inclusive 0..65536 | score, not statistical probability |
| Pitch output | i32 mdeg | [-90,000,+90,000] |
| Projected angular rate | i32 mdeg/s | bounded by corrected vector norm, subject to rounding tolerance |

Calibration: corrected = round((raw - offset)*scale_ppm/1,000,000).
Widen before subtract/multiply; at worst 16.5e6*1.1e6 < 1.82e13.
Reject invalid calibration atomically. Input magnitude validation precedes
every transform, so even i32::MIN cannot be negated in i32. Saturated
accelerometer may be unavailable while a valid gyro continues degraded.
Any missing/saturated/invalid gyro prevents propagation. Require coherent
sample axes; no partial stale samples. Sum three squares in i64: for accel
20e6 per axis < 1.2e15; for gyro raw and calibrated domains < 1e14.

All signed division and fixed-point product rounding are nearest with ties
away from zero; explicit floor integer square root followed by a documented
nearest division for normalization. For arbitrary nonzero vectors first
left-shift all components by the same power of two, if necessary, until the
largest magnitude is at least 2^29 (no shift if already there). This preserves
direction exactly, prevents a coarse integer norm from dominating precision
for low-magnitude raw ug vectors, and bounds the largest scaled magnitude
by max(2^30, 1.42*2^30). Compute the norm from the scaled squares; normalization uses round(component*2^30/norm). Raw
unscaled accel norm is used separately for confidence (sqrt floor error <1ug).
No dependence on host floating point,
release overflow wrapping, implicit narrowing, or panic on external inputs.
Every intermediate conversion is checked or proved safe. State updates
are transactional; fault/diagnostic changes are allowed as explicitly
specified, but never silently advance the last accepted estimate.

## 5. Prediction

With body-frame gyro angular rate omega, u_dot = -omega cross u.
For each valid sample use the current corrected gyro as the rate over the
preceding interval (zero-order hold assumption; the sample timestamps and
truth model must distinguish this approximation from arithmetic error).

Let d = omega*dt in radians. Compute each Q30 component using
round(rate_mdeg_s*dt_us*18740330 / 1,000,000,000).
The numerator before conversion is bounded by 3.749e17, within i64;
18740330 approximates 2^30*pi/180. Max norm d is 20 degrees (0.3491 rad)
over the full admitted interval. Apply the fifth-order exponential series:

    p = u + A*u + A^2*u/2! + A^3*u/3! + A^4*u/4! + A^5*u/5!
    A*v = -(d cross v)
    u_pred = normalize(p)

Evaluate via recurrence term_k = A*term_(k-1)/k, round each Q30 operation
consistently. Fixed five iterations, no dynamic loop bound. For valid inputs,
each term norm is bounded by 0.35^k/k! plus quantization margin. The
conservative pre-normalization component bound is 1.42 Q30; squared sum
using component bounds < 3*(1.42*2^30)^2 < i64::MAX. Each cross product
subtraction bounded by 2*(0.35*2^30)*(1.42*2^30) < 1.2e18. Use i64
through pre-normalization; normalization numerator < 1.42*2^60.
Explicitly validate norm before normalization; no zero denominator.
The series remainder bound exp(0.35)*0.35^6/6! < 3.7e-6 in vector norm
(about 0.00022 degree direction error per step, conservative); actual
accumulated error will be independently measured. Very small rotations
remain represented in Q30 instead of rounding each integration to mdeg.
A missing interval is not extrapolated. After invalid dt or gyro loss,
require reinitialization before another valid estimate.

## 6. Accelerometer reference and fusion

Compute norm with a bounded integer square root (at most 32 radix-2
iterations per u64). Zero or norm below 0.25g, saturation, missing or
out-of-domain input is an unavailable reference. Normalize the usable
measurement to Q30, preserving quadrants. For pitch output use fixed
24-step integer CORDIC vectoring in microdegrees after sqrt of lateral
components; explicit zero, sign, quadrant and near-singularity treatment.
A LUT would add storage/interpolation and polynomial atan would require
region boundaries; CORDIC uses shifts/adds and constant iteration count.
Do not compute Euler angles in the fusion loop itself except snapshot
output when needed. CORDIC input scaling and growth must be verified
(the vectoring gain is about 1.647; use i64 intermediates).

Use normalized linear interpolation of gravity vectors, not Euler angles:

    innovation = norm(u_acc - u_pred)
    q = min(q_norm, q_innovation)
    weight = (dt / (tau + dt)) * q_effective
    u_next = normalize((1-weight)*u_pred + weight*u_acc)

The Q16 score is full scale (65536) within full-confidence limits, linearly decreased to zero
at rejection limits (innovation uses chord distance equivalent to angle).
Initial reference configuration: norm error <= 0.05g full, >= 0.15g zero;
innovation <= 3 degrees full, >= 12 degrees zero; tau = 500ms.
Configurable tau range 100ms..5s. Chord boundaries are precomputed integer
constants for the selected angles (Q30 chord for 3deg = 56214568, for 12deg = 224473166); no runtime floating point. The initial angle gates are constants, not runtime user-tunable angles. Configured
limit ordering validated. Gain Q16 from dt/(tau+dt) would round to zero for
some products at small confidence; compute the product with the score in
one wide operation for Q30 effective gain. Use i64 for convex combination,
normalize with checked norm. Rejected reference means weight exactly zero.
Evaluate chord squares with widened checked u64 sums (each difference is <=2*2^30, the three-square component bound is 3*2^62 < u64::MAX). The innovation gate makes antipodal blending inadmissible. The correction
does not adapt bias. Per-sample acceleration jerk is not a hard gate:
at 416 Hz noise can dominate finite differences, and genuine rotations
also change specific force. An optional rotation-compensated temporal
consistency monitor may be evaluated with independent traces; not silently
added or used as proof of stationarity. Track persistence of low confidence.

Confidence decreases immediately; on recovery limit growth to one full-scale
per 500ms, using elapsed time and a fractional remainder (or a finer internal
scale). Do not require an already fully recovered confidence to start
correction. Confidence below 0.5 or unavailable accelerometer => Degraded.
After 2s continuously degraded => Invalid, reinitialization required.
After recovery, require 200ms continuously effective score >=0.5 before
Valid. Initial acquisition establishes a high-confidence reference only
under explicit stationary acquisition conditions below. These values are
proposed test configuration, not identified robot dynamics; tuning rules
must be independently validated before any hardware use.

## 7. Calibration, initialization and observability

Known offsets/scales are separate from estimation of parameters and
application of mounting. Automatic estimation is limited to initial gyro
offset: explicit caller assertion of physically immobilized fixture,
plus uninterrupted samples for at least 2s, corrected accelerometer norm
within +/-0.05g, accelerometer component range <=0.03g over the window,
raw/scale-adjusted gyro vector norm <=20 deg/s and each axis peak-to-peak
<=1 deg/s. Compute arithmetic mean of raw gyro in bounded sums (max
4001 samples at 500us over a 2s inclusive window; cap at 4001; raw sum
<8.1e9). Reject means exceeding permitted +/-20 deg/s and reset on
invalid/late samples. The window criteria are conservative consistency
checks, not a sensor-only proof of immobility: constant rotation about
vertical, steady biased movement or constant linear acceleration can
be indistinguishable. A trusted physical immobilization assertion is a
precondition, not an observed fact. No accelerometer bias fitting from
a single pose; known calibration can be supplied from external multi-pose
work. No persistence or online temperature compensation in ATT-00.

Initialize from at least 200ms of coherent stationary observations with
accepted known or estimated calibration, corrected gyro norm <=2 deg/s,
accel norm within +/-0.05g and component ranges <=0.03g. Seed from
normalized arithmetic mean, not from a single sample. Bound window to
401 samples for 500us minimum. Explicit reset discards temporal and
fusion history; configuration/calibration kept only according to documented
API choice. Calibration changes invalidate current attitude and require
initialization. Temperature-induced residual bias remains a physical error.

Six axes do not determine yaw or yaw bias globally. More importantly,
a tilted static sensor and a differently oriented linearly accelerating
sensor can yield identical specific force and gyro sequences. In particular
a rotation of the measured unit gravity vector can preserve norm exactly.
Magnitude, innovation, persistence and temporal heuristics cannot
guarantee detection of all translation. No stochastic confidence, absolute
navigation, velocity or position claim. Do not equate Valid with proven
physical correctness or safety.

## 8. State and supervision

States: Uninitialized, Initializing, Valid, Degraded, Invalid. Invalid after
gyro source failure, bad time, normalization/arithmetical failure or prolonged
degraded operation; reset/reinitialize explicitly. Before initialization
successful samples populate only the bounded initial window. Valid updates
publish one coherent snapshot; transient accelerometer rejection publishes
gyro-only Degraded with its timestamp and clear diagnostic. A bad gyro,
repeated or regressed time, too short/large dt or bad numeric input publishes
fault metadata but does not update the accepted vector or timestamp.
Treat old snapshots as diagnostic, never silently fresh. Configuration
or reset events clear accepted snapshot validity. Invalid state does not
auto-recover on unrelated valid samples. Degraded remains available for
monitoring, never authorizes motor operation in ATT-08.

Snapshot: optional vector, pitch and projected gyro rate with extraction
validity, corrected gyro vector, sample_us, state, current raw and effective
confidence scores, calibration/bias values, rejection/saturation reasons,
fault. Explicit freshness query with caller-supplied now_us and maximum age;
reject time regression, do not claim a stopped stream detects itself.
Independent watchdog and electrical inhibit stay outside the estimator.

## 9. Prospective acceptance tests (frozen on approval)

All thresholds below are design proposals, not measured PASS results.
Use independent f64 analytic rotation matrices and synthetic specific force
with separately recorded orientation, rate, gravity, acceleration, noise,
bias, quantization and timestamps; seeds 0, 7, 42. A change to a threshold
requires an explicit justified design revision and independent review, not
post-hoc relaxation.

| ID | Scenario and metric | Proposed acceptance |
| --- | --- | --- |
| N1 | all 24 proper permutations, invalid/reflected axes, scales/offsets, extreme accepted/rejected inputs | exact rounded reference; no panic/unchecked overflow |
| N2 | normalized nonzero admissible vectors, dense orientation grid incl. axes and boundaries | vector norm error <= 8 Q30 LSB; orientation <=0.002 degrees versus equivalent input oracle |
| N3 | pitch extraction for nonsingular orientations incl. quadrants | <=2 mdeg vs oracle; singular output rejected; inverted not admissible for control |
| N4 | independent constant-rate prediction, 1..2000 deg/s in multiple axes, dt extremes and jitter | single-step direction error <=0.001 degree versus exact rotation of quantized input; 60s sparse 10ms max-rate rotation <=1 degree cumulative arithmetic error |
| N5 | 1 mdeg/s constant rotation, dt=500us and 2404us, 60s, gyro-only math | absolute integrated change error <=2 mdeg; no systematic zeroing |
| N6 | fusion against independent real-valued recurrence on identical quantized inputs and score decisions, 10s | <=0.01 degree; confidence and time behavior exact within one Q16 LSB |
| C1 | known offsets/scales, stationary accepted window and movement/rejected window | exact known calibration; gyro mean <=1 mdeg/s from rounded injected mean without noise; bad window never accepted |
| S1 | static orientations (pitch -80..80; roll -30..30), no noise, valid reference | <=0.01 degree initial and after 10s; no drift or false faults |
| S2 | static upright, deterministic independent acceleration noise +/-0.002g per axis, gyro noise +/-0.05 deg/s per axis, 10s | after 2s RMS <=0.2 degree, peak <=0.5 degree; state Valid |
| D1 | pure pitch 10deg sine 1Hz; combined pitch 10deg, roll 15deg, yaw 45deg sinusoidal at 0.5/0.7/1Hz; jitter 1500..3500us | no translation, noise as S2; pitch RMS <=0.4 degree, peak <=1 degree, fitted phase lag <=5ms relative to sample time |
| D2 | one constant 45deg/s rotation for 1s, then rest; pure gyro bias 0.2deg/s residual | no translation: maximum error <=1 degree; bias effect with gravity reference characterized; gyro-only drift measured separately |
| P1 | upright, pulses of +/-0.3g longitudinal/lateral and 0.5g vertical for 500ms, gyro ideal, signs both ways | reject if norm or innovation crosses rejection limit; zero correction when rejected, peak pitch error <=0.5 degree; Degraded (never authorize control) |
| P2 | 20Hz +/-0.25g sine vibration and a saturated shock; deterministic mixed force/rotation | explicit flag rejection and transactional gyro propagation; characterize peak/RMS error by trace; no unsafe interpretation; for zero confidence runs no accel correction |
| P3 | norm-preserving false gravity rotation of 20deg for 500ms, starting valid, ideal gyro | innovation reject at >=12deg despite 1g norm; no accel correction; return to Valid within 1.5s after clean input if no invalidation |
| P4 | indistinguishable norm-preserving 2deg false gravity for 1s, and gradual drift toward false 10deg vector | demonstrate ambiguity and report error/state/confidence (no universal error or detection claim); test must not label contaminated attitude physically proven |
| P5 | persistent detectable perturbation >=2s, then clean return | Invalid latched; reset/reinitialize required; no automatic recovery |
| T1 | timestamps duplicate, regress, 0/499/500/10000/10001us, missing sources, boundary flags | exact state/fault transitions and no partial estimate mutation; actual dt used |
| B1 | integration with balance-control, valid fresh, stale, singular, inverted and degraded estimates | only valid fresh upright in configured robot envelope can arm/drive; preserve all historical PD/PID tests and sign/timing/fault contracts |
| R1 | code audit, mutations listed in mandate Q10, debug/release, rustdoc strict and embedded checks | all historical/new tests pass; each mandatory mutation killed or justified as equivalent; no unsafe/alloc/float/dependency on PID |
| R2 | state footprint and execution | estimator state <=512 bytes; no heap; 5 propagation iterations, bounded sqrt and 24 CORDIC iterations; characterize worst-case instruction paths; provisional ESP32-S3 target <=250us per update (10.4% of 2404us), measured later, not host-proven; target timing unqualified until then |

For D1 define phase lag by fitting known pitch frequency to output after
initial stabilization; compare at actual irregular timestamps. Separate
sensor quantization, temporal sample-and-hold model errors, filter errors
and numeric approximation. N4 uses the exact same rate/interval contract
as production (different independent algorithm). Worst-case tests must
exercise debug/release arithmetic and direction wrap/singularity paths.
For P2 and P4 characterization is the pass criterion, not a promise of
physical detection; demonstrate explicitly any failure to reject. No
hardware timing PASS until actual target execution is measured.

## 10. Numerical error budget and residual risks

Quantization of original ug input alone contributes approximately
sqrt(3)*0.5ug / 1g radians at 1g (~0.00005deg). This is interface quantization only, not a claim about the physical IMU LSB, which the eventual driver and bench must characterize. Original mdeg/s rounding
is <=0.5mdeg/s per axis, potentially accumulating ~0.052deg vector-angle
error over 60s without accelerometer correction. Q30 component LSB is
9.31e-10, or about 0.000000053deg near unit magnitude; per-step rounding,
normalization and series truncation still accumulate. At 2deg/s bias,
gyro-only drift can reach 4deg in 2s independently of numerical precision.
CORDIC output rounding <=0.5mdeg plus internal error; test <=2mdeg.
Fixed-point confidence is a discretized heuristic. Acceleration-dependent
error can exceed all numerical bounds and cannot be verified away.
The 416Hz timing target includes driver, PID and motor supervision.
Use bounded loops, inspect generated target code and count expensive
64-bit divides/sqrt paths. Host wall time is not ESP32-S3 WCET. A failure
of R2 is a design/implementation issue, not permission to increase bounds
silently. Physical thresholds, motor polarity, IMU range and temperature
behavior remain bench-qualification items.

## 11. Gate

ATT-01 is a proposed design. Do not create the production crate, alter
existing controller contracts or start ATT-02 before maintainer approval.
At ATT-02..08 associate each implementation increment with tests, a
separate identifiable commit and a review gate. ATT-09 is independent
qualification with reproducible traces, exact candidate SHA, Q01..Q12,
mutation evidence, host and target builds. Keep PR in Draft; no merge.
