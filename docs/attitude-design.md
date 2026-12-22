# ATT-01 — Attitude estimation design

Status: PROPOSED R1 — revised after maintainer review of 00ae9fc; maintainer approval required; no production implementation.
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
The new path must refuse new arming on gyro-only, invalid, stale or uninitialized
estimates. Already armed control may continue on a fresh, explicitly bounded
gyro-only estimate only under the eligibility contract in section 8. Invalid
or expired estimates latch a controller fault. The legacy PID contracts are
not widened silently. This is a proposed software contract, not authorization
to operate a physical robot without independent bench qualification.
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
up-direction observation only when linear acceleration is negligible or
an independently justified acceleration estimate has been subtracted.

Pitch theta = atan2(-u_x, sqrt(u_y^2 + u_z^2)), range [-90,+90] degrees.
Positive right-hand rotation about +Y causes positive pitch (nose down).
For pure pitch, u=(-sin(theta),0,cos(theta)). The projected gyro rate is
theta_dot = (omega_y*u_z - omega_z*u_y) / sqrt(u_y^2+u_z^2).
It agrees with the existing external derivative on planar motion and does
not differentiate the filtered angle. It represents the gyro-predicted
kinematic rate, not the derivative of the accelerometer correction.
Do not present it as valid when sqrt(u_y^2+u_z^2) < sin(5 degrees).
The implemented discrete singularity predicate (N3) uses internal Q40
components: floor(sqrt(u_y^2+u_z^2)) < round(sin(5 degrees)*2^40)
= 95,828,752,579. Equality is nonsingular. This predicate governs the
quantized state, not the continuous input before normalization. The
ATT-04 independent boundary campaign (122,506,006 vectors) observed 30
differences from the continuous predicate, all within 0.523 Q40 LSB of
its threshold (<1 LSB observed; not a general error bound). No pitch
accuracy tolerance or control envelope is changed.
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
| dt | u32 us | arithmetic hard domain [500,10,000]; reference normal [1,000,5,000]; bounded exceptional interval per section 8 |
| Up vector and increments (internal) | i64 signed Q40 (1 = 2^40) | normalized vector; up vector per-axis within [-1,+1]; d norm <=0.35 |
| Public up vector | i32 signed Q30 | rounded projection for consumers only; never fed back into internal state |
| Intermediate products | i64/u64 and explicitly bounded i128/u128 | wide products for Q40 cross products, normalization and gain; checked conversion |
| Fusion confidence | unsigned Q16 inclusive 0..65536 | heuristic score, not probability |
| Effective fusion gain | signed Q40 | convex weight in [0,1] |
| Pitch output | i32 mdeg | [-90,000,+90,000] |
| Projected angular rate | i32 mdeg/s | bounded by corrected vector norm, subject to rounding tolerance |

Calibration: corrected = round((raw - offset)*scale_ppm/1,000,000).
Widen before subtract/multiply; at worst 16.5e6*1.1e6 < 1.82e13.
Reject invalid calibration atomically. Input magnitude validation precedes
every transform, so even i32::MIN cannot be negated in i32. Saturated
accelerometer may be unavailable while a valid gyro continues in bounded gyro-only mode.
Any missing/saturated/invalid gyro prevents propagation. Require coherent
sample axes; no partial stale samples. Sum three squares in i64: for accel
20e6 per axis < 1.2e15; for gyro raw and calibrated domains < 1e14.

All signed division and fixed-point product rounding are nearest with ties
away from zero; explicit floor integer square root followed by a documented
nearest division for normalization. Scale nonzero physical vectors up by a
common power of two until the largest magnitude is at least 2^39, without
exceeding 2^40 when scaling is required. Already-scaled prediction vectors
may have components up to 1.42*2^40. Calculate squares in u128; normalization
uses round(component*2^40/norm). Raw unscaled acceleration norm is used
separately for confidence (sqrt floor error <1ug). A u128 integer square root
requires at most 64 radix-2 iterations (u64 at most 32). Validate nonzero norms
and component bounds before products. No dependence on host floating
point, release overflow wrapping, implicit narrowing, or panic on external
inputs. Every intermediate conversion is checked or proved safe. State updates
are transactional; fault/diagnostic changes are allowed as explicitly
specified, but never silently advance the last accepted estimate.

The optional acceleration-hint interface (section 6) uses signed i32 ug in
the body frame, a coherent u64 sample timestamp, explicit provenance and
validity, and a conservative total error bound in ug. The per-axis input
bound is +/-20,000,000 ug; widen subtraction and allow gravity-reference
components up to +/-40,000,000 ug (otherwise reject reference), with its
unscaled square sum <=4.8e15. Geometry is separate, in signed i32
micrometres, each axis within +/-2,000,000 um as a generic representation
bound, not an actual robot dimension. No floating point or allocation.

## 5. Prediction

With body-frame gyro angular rate omega, u_dot = -omega cross u.
For each valid sample use the current corrected gyro as the rate over the
preceding interval (zero-order hold assumption; distinguish sampling-model
error from arithmetic error).

Let d = omega*dt in radians. Compute each Q40 component using
round(rate_mdeg_s*dt_us*19190098069 / 1,000,000,000).
19190098069 = round(2^40*pi/180). The numerator is <=3.839e20, requiring
i128; norm d <=20 degrees (0.3491 rad) over the hard admitted interval.
Apply the fifth-order exponential series:

    p = u + A*u + A^2*u/2! + A^3*u/3! + A^4*u/4! + A^5*u/5!
    A*v = -(d cross v)
    u_pred = normalize(p)

Evaluate via recurrence term_k = round((A*term_(k-1))/k), with one rounded
division by k*2^40 on each widened cross component. Exactly five iterations.
For valid inputs, each term norm is bounded by 0.35^k/k! plus quantization
margin. Conservative pre-normalization component bound 1.42*2^40.
Squared sum <3*(1.42*2^40)^2 <2^83; cross subtraction
<=2*(0.35*2^40)*(1.42*2^40) <2^81; normalization numerator
<=1.42*2^80 <2^81. These bounds fit signed i128 (and squared sums fit
u128). Normalize in Q40, including after fusion; do not round the state
to Q30 between updates. The series remainder bound
exp(0.35)*0.35^6/6! <3.7e-6 in vector norm remains unchanged. Actual
cumulative error must be independently measured.

R1 rationale: Q30 per-step increments at 1 mdeg/s, 500us equal
9.370165 LSB, which round to 9, yielding 57.6297 mdeg in 60s from increment
quantization alone (2.3703 mdeg error, exceeding N5). At 2404us the same
estimate is approximately 59.9311 mdeg (constant-step approximation). In Q40, the corresponding increments are
9595.049 and 46132.996 LSB, yielding increment-only errors of
0.000307 and 0.000006 mdeg over 60s. The internal vector is also Q40 to avoid
reintroducing systematic rounding through repeated cross products or
normalization. Do not relax N5. Q40 replaces the rejected Q30 internal
contract; wide arithmetic performance must be characterized, not assumed.
Bounded exceptional timing and gyro availability are specified in section 8.

## 6. Accelerometer reference and fusion

Compute norm with a bounded integer square root (at most 32 radix-2
iterations per u64 for raw physical norm; 64 per u128 for Q40). Zero or norm below 0.25g, saturation, missing or
out-of-domain input is an unavailable reference. Normalize the usable
measurement to Q40, preserving quadrants. For pitch output use fixed
24-step integer CORDIC vectoring in microdegrees after sqrt of lateral
components; explicit zero, sign, quadrant and near-singularity treatment.
A LUT would add storage/interpolation and polynomial atan would require
region boundaries; CORDIC uses shifts/adds and constant iteration count.
Do not compute Euler angles in the fusion loop itself except snapshot
output when needed. CORDIC input scaling and growth must be verified
(the vectoring gain is about 1.647; use i64 intermediates, including if Q40 input is used).

Use normalized linear interpolation of gravity vectors, not Euler angles:

    innovation = norm(u_acc - u_pred)  # u_acc from the selected reference, see below
    q = min(q_norm, q_innovation)
    weight = (dt / (tau + dt)) * q_effective
    u_next = normalize((1-weight)*u_pred + weight*u_acc)

The Q16 score is full scale (65536) within full-confidence limits, linearly decreased to zero
at rejection limits (innovation uses chord distance equivalent to angle).
Initial reference configuration: norm error <= 0.05g full, >= 0.15g zero;
innovation <= 3 degrees full, >= 12 degrees zero; tau = 500ms.
Configurable tau range 100ms..5s. Chord boundaries are precomputed integer
constants for the selected angles (Q40 chord for 3deg = 57563718088, for 12deg = 229860521593); no runtime floating point. The initial angle gates are constants, not runtime user-tunable angles. Configured
limit ordering validated. Gain Q16 from dt/(tau+dt) would round to zero for
some products at small confidence; compute the product with the score in
one wide operation for Q40 effective gain using i128. Use i128 for convex combination,
normalize with checked norm. Rejected reference means weight exactly zero.
Evaluate chord squares with widened checked u128 sums (each difference is <=2*2^40, the three-square component bound is 3*2^82 <2^84). The innovation gate makes antipodal blending inadmissible. The correction
does not adapt bias. Per-sample acceleration jerk is not a hard gate:
at 416 Hz noise can dominate finite differences, and genuine rotations
also change specific force. An optional rotation-compensated temporal
consistency monitor may be evaluated with independent traces; not silently
added or used as proof of stationarity. Track persistence of low confidence.

### 6.1 Reference acceptance and recovery

Distinguish raw reference score from effective correction weight and state.
Raw score <0.5 (32768 Q16) or missing/saturated accel => GyroOnly:
zero accelerometer correction, no bias adaptation. The filter keeps
propagating only with coherent valid gyro. Reference score >=0.5 is a candidate
for recovery; require continuously acceptable samples for 50ms measured from
the first acceptable sample (no retroactive timestamp credit). Until then
the same gyro-only episode and zero correction persist. A rejected sample
restarts confirmation but not the episode timer. After confirmation,
transition to Valid and smoothly ramp effective score from zero at a full
scale per 500ms. Raw score decreases immediately; effective score is capped
by raw score. A new loss before effective score has reached 0.5 continues
the original episode rather than resetting its budget. Charge all elapsed
time until the raw reference is confirmed and the next valid update; do
not extend the episode past its deadline just because recovery has begun.
At elapsed >=500ms before confirmed recovery, invalidate even if that
sample would complete recovery. Compare using checked elapsed arithmetic.
A confirmed recovery permits the gradual correction even if effective
score remains below 0.5. Expose both scores and recovery progress.
For new arming require effective score >=0.5 for 200ms in addition to
all other checks. These are prospective values, not identified dynamics.
See section 8 for explicit continuation contract and timeout.

### 6.2 Optional acceleration compensation (interface reservation)

The accelerometer measures specific force at its own location I, not
necessarily the wheel axle O. For a rigidly mounted IMU, with r from O
to I in the body frame and angular quantities in radians-based units:

    a_I,B = a_O,B + alpha_B cross r_B + omega_B cross (omega_B cross r_B)
    f_B = a_I,B + g*u_B
    u_acc = normalize(f_B - a_I,B)

For planar pitch and an IMU h above the axle, in body coordinates
alpha cross r = (h*theta_ddot,0,0) and omega cross (omega cross r)
= (0,0,-h*theta_dot^2) for omega,alpha about +Y. The axle acceleration
must be transformed into body coordinates using the relevant orientation;
the generic estimator cannot assume the axle is its origin.

Reserve an optional per-sample acceleration hint in ATT-02: predicted
linear acceleration at the IMU location in body-frame ug, timestamp
exactly equal to the coherent IMU sample, explicit source/provenance
(command-model vs independently observed), validity and conservative
total vector error bound (including lever-arm, orientation, age and
actuator errors). Absence is explicit. Reserve optional rigid mount
geometry r_B relative to a caller-declared body reference point, expressed
in micrometres as in section 4. The caller-side motion model produces
the total acceleration at I; geometry is available to that model, not
applied a second time by the estimator. Do not subtract gravity or
include it as an acceleration hint. Angular acceleration may be supplied
by a model or independently estimated; do not differentiate noisy gyro
or count the same terms twice in the generic estimator.

Wheel step rate and its time derivative are command information, not
measured wheel speed/acceleration. Conversion needs wheel radius, executed
step rate rather than a future request, angular orientation, and bounds
for slip, missed steps, motor/dynamics limits and timing. A command
derived estimate cannot be treated as ground truth. Correlation with
the balance controller creates a possible feedback path into the
estimator; it must be tested separately. With no valid hint, use the
uncompensated reference; expose the absence and retain the six-axis
observability limitation. With malformed/stale/unqualified hints, reject
hint explicitly, fall back to uncompensated evaluation and report the
reason, never silently assume zero actual translation.

ATT-06 shall qualify the optional generic subtraction and gating with
synthetic ground truth and bounded model errors. Initial experimental
acceptance: only explicitly enabled, time-coherent hints whose certified
total uncertainty <=0.02g; gate the residual norm/innovation conservatively
including that uncertainty (increase each observed deviation by its
possible worst-case error; angle/chord uncertainty from residual vector
norm, reject if no finite bound). Treat exact synthetic hints as an oracle
case, not an implementation premise. Production robot default remains
disabled until SIM-00/ATT-08 and hardware evidence justify an uncertainty
bound. No wheel-specific model or online acceleration inference in the
generic crate. The reserved interface avoids redesign later and preserves
the option of measured wheel motion or external aid. Compensation does
not resolve arbitrary unobserved acceleration or yaw.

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
guarantee detection of all translation. Additional trustworthy acceleration
information can reduce this ambiguity, but a commanded wheel rate is
not an independent measurement and cannot certify it away. No stochastic confidence, absolute
navigation, velocity or position claim. Do not equate Valid with proven
physical correctness or safety.

## 8. State and supervision

States: Uninitialized, Initializing, Valid, GyroOnly, Invalid. Separate
estimate freshness (timestamp) and correction confidence from control
eligibility. Only an initialized attitude can enter GyroOnly. A fresh
gyro-only vector may continue to be published with zero accel correction;
it must not be used to arm a new controller.

### Bounded continuation

An already armed balance controller may continue only if all of these
conditions hold: the estimate is fresh and coherent, pitch and projected
rate are available, upright and lateral/tilt limits hold, gyro data is valid
and within calibrated domains, timing lies within both estimator and PID
contracts, and a non-expired gyro-only continuation budget was established
from a previous accepted Valid sample. No new arm in GyroOnly. The
provisional maximum elapsed episode time is 500ms, measured from the
last normal accepted reference before loss. Once spent, no refresh by
a single good sample or repeated arm. A new episode budget is only available
after confirmed recovery (section 6.1) and effective reference score >=0.5
continuously for 200ms; until then the previous episode deadline is retained
for subsequent loss. Even if a recovered estimate is Valid during ramp,
another loss before budget requalification cannot renew it.

A duration alone does not bound physical attitude error. Use configured
qualified residual gyro vector error bound b (including bias/noise/scale
over the admitted operating envelope) and a sampling-model error budget.
Assuming an independently defensible last-reference error E0, the
propagated angle error is bounded by E0 + b*T + numerical and sampling
error. Proposed qualification configuration: b <=2deg/s, gyro-only
incremental error allowance 1.1deg, T <=500ms; charge b*T plus numerical
and sampling allowances, expire at the **earlier** of time and error
limits. Report accumulated bound as conditional, not a measured
probability or absolute attitude certification. No physical continuation
authorization until residual bias/rate, reference uncertainty, timing,
controller tilt margin and safety envelope are validated. A bound on
gyro drift does not repair a wrong initial attitude. If this configuration
cannot be justified, continuation is disabled, not assumed safe.

### Timing policy

Use last accepted sample timestamp for propagation and true elapsed
time; never count repeated samples as fresh or integrate them. A duplicate
or short interval is a dropped observation (diagnostic, no state mutation);
no synthetic motor update, no stale timestamp promotion, independent
freshness watchdog still applies. Time regression indicates clock
integrity failure => Invalid; explicit reset. Missing/invalid/saturated gyro
at a new timestamp is not an accel-only continuation and must be treated
as fatal to the estimate. A missing sample with no intervening reported
gyro fault can be bridged on a later coherent valid gyro if the actual gap
is within configured hard domain (max 10ms), the old snapshot has not already
expired at the controller, and the same interval is admitted by PID.
Nominal dt above 5ms and within 10ms is exceptional, gyro-only for that
update, no accelerometer correction. A qualified bound on angular
acceleration A permits conservative hold error <=A*dt^2/2; add this
to sampling-error budget using consistent radians or degree units. Without
an established bound, reject exceptional gap; do not invent missing
samples or relax watchdog/PID timing limits. No momentarily stale control
resumes automatically after its fault is latched. ATT-08 must jointly
qualify compatible timing configuration; legacy modes remain unchanged.

Bad numeric input, hard time gap, gyro failure, invalid geometry for
pitch extraction in the control path, prolonged/over-budget gyro-only
continuation or integrity failure => Invalid or controller fault as
appropriate. Publish fault metadata but never mutate accepted vector/time
on a rejected update. Reset/reinitialize explicitly for Invalid; do not
require stationary initialization after an ordinary short accel-only
rejection that recovers before its budget expires. Invalid does not
auto-recover on unrelated valid samples. The controller may limit or
refuse continuation more strictly, never less strictly. Physical motor
inhibit remains outside this crate.

Snapshot: optional Q30 vector (from Q40 internal state), pitch/projected
gyro rate and extraction validity, corrected gyro vector, sample_us,
state, raw reference and effective confidence, hint provenance/acceptance,
calibration/bias, rejection/saturation reasons, episode elapsed/remaining
duration, conditional drift budget and fault. Explicit freshness query with
caller-supplied now_us and maximum age; reject time regression. Independent
watchdog and electrical inhibit stay outside the estimator.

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
| N2 | normalized nonzero admissible vectors, dense orientation grid incl. axes and boundaries | internal vector norm error <=8 Q40 LSB; public Q30 vector norm error <=8 Q30 LSB; orientation <=0.002 degrees versus equivalent input oracle |
| N3 | pitch extraction for nonsingular orientations incl. quadrants | <=2 mdeg vs oracle; singular output rejected by the discrete Q40 predicate in section 3; inverted not admissible for control |
| N4 | independent constant-rate prediction, 1..2000 deg/s in multiple axes, dt extremes and jitter | single-step direction error <=0.001 degree versus exact rotation of quantized input; 60s sparse 10ms max-rate rotation <=1 degree cumulative arithmetic error |
| N5 | +/-1 mdeg/s constant rotation, all axes and mixed directions, dt=500us and 2404us (final interval adjusted or oracle evaluated at actual timestamp), jitter and non-axis-aligned starting vectors; 60s gyro-only numeric primitive isolated from supervision timeout | absolute integrated change error <=2 mdeg versus independent analytic rotation; no systematic zeroing; specifically kill mutation reducing internal increments or state to Q30 |
| N6 | fusion against independent real-valued recurrence on identical quantized inputs and score decisions, 10s | <=0.01 degree; confidence and time behavior exact within one Q16 LSB |
| C1 | known offsets/scales, stationary accepted window and movement/rejected window | exact known calibration; gyro mean <=1 mdeg/s from rounded injected mean without noise; bad window never accepted |
| S1 | static orientations (pitch -80..80; roll -30..30), no noise, valid reference | <=0.01 degree initial and after 10s; no drift or false faults |
| S2 | static upright, deterministic independent acceleration noise +/-0.002g per axis, gyro noise +/-0.05 deg/s per axis, 10s | after 2s RMS <=0.2 degree, peak <=0.5 degree; state Valid |
| D1 | pure pitch 10deg sine 1Hz; combined pitch 10deg, roll 15deg, yaw 45deg sinusoidal at 0.5/0.7/1Hz; jitter 1500..3500us | no translation, noise as S2; pitch RMS <=0.4 degree, peak <=1 degree, fitted phase lag <=5ms relative to sample time |
| D2 | one constant 45deg/s rotation for 1s, then rest; pure gyro bias 0.2deg/s residual | no translation: maximum error <=1 degree; bias effect with gravity reference characterized; gyro-only drift measured separately |
| P1 | upright, pulses of +/-0.15g and +/-0.3g longitudinal/lateral and 0.5g vertical for 300ms, gyro ideal, signs both ways | zero correction below score 0.5, peak pitch error <=0.5 degree on rejected-reference runs; GyroOnly and bounded eligibility for already armed control; no new arm; recover without reset after 50ms of acceptable reference if within budget |
| P2 | 20Hz +/-0.25g sine vibration and a saturated shock; deterministic mixed force/rotation | explicit flag rejection and transactional gyro propagation; characterize peak/RMS error by trace; no unsafe interpretation; for zero confidence runs no accel correction |
| P3 | norm-preserving false gravity rotation of 20deg for 300ms, starting valid, ideal gyro; second run 500ms | innovation reject at >=12deg despite 1g norm; zero correction; return to Valid in first run after confirmation; in second run timeout before late recovery, no automatic reinit |
| P4 | indistinguishable norm-preserving 2deg false gravity for 1s, and gradual drift toward false 10deg vector | demonstrate ambiguity and report error/state/confidence (no universal error or detection claim); test must not label contaminated attitude physically proven |
| P5 | persistent rejected reference, including 499/500/501ms elapsed, recovery interrupted by single good samples, repeated sub-budget pulses, and repeated arm | expire at elapsed >= configured 500ms or when error budget is exhausted, whichever is earlier; Invalid latched until explicit reset; no budget renewal without confirmed and requalified recovery |
| T1 | duplicate, regression, 0/499/500/1000/5000/10000/10001us, single missing sample, invalid gyro, watchdog and strict PID interval | exact drop/bridge/fault behavior, no partial estimate mutation, no fabricated timestamp; bridge only with coherent gyro, admitted interval, qualified hold-error budget and unexpired watchdog; invalid gyro never accepted |
| B1 | integration with balance-control, valid fresh, gyro-only, stale, singular, inverted, expired estimates | new arm requires reference-ready Valid; eligible gyro-only only continues already armed within both budgets and all existing limits; expiry/invalid/stale fault latches; no repeat-arm budget bypass; preserve historical PD/PID tests and sign/timing/fault contracts |
| A1 | compensation vector signs, axle/IMU point, lever arm, timestamp, absent/invalid/too uncertain hint, wrong provenance, double compensation mutation | exact rigid-body synthetic oracle for hint generation and subtraction; invalid hint explicitly rejected; no gravity subtraction twice; command model not implicitly trusted |
| D3 | dynamically coupled nonlinear cart/pendulum trajectories, independent truth, IMU lever-arm offsets, same inputs with no hint, exact hint, bounded-error hint, bad hint or command mismatch | characterize all variants; exact compensated noiseless pitch RMS <=0.4 degree, peak <=1 degree, no false gyro-only or fault in admissible traces; bounded-error compensation (<=0.02g total vector error) RMS <=1.5 degree, peak <=2.5 degree when test is within stated reference gates; gross/unqualified hints rejected; time and fault policies independently verified; no universal error guarantee without hint |
| R1 | code audit, mutations listed in mandate Q10 plus Q30 truncation, timer renewal, expired control authorization, hint validity/sensor-point double counting; debug/release, rustdoc strict and embedded checks | all historical/new tests pass; each mandatory mutation killed or justified as equivalent; no unsafe/alloc/float/dependency on PID |
| R2 | state footprint and execution | estimator state <=512 bytes; no heap; 5 propagation iterations, bounded sqrt and 24 CORDIC iterations; characterize worst-case instruction paths including software i128 division and u128 sqrt; provisional ESP32-S3 target <=250us per update (10.4% of 2404us), measured later, not host-proven; target timing unqualified until then |

### 9.1 D3 — Coupled motion oracle

Use a planar point-mass inverted pendulum of length l mounted on a horizontal
cart (cart mass M, bob mass m), theta positive forward. An independent host
oracle uses SI units and nonlinear dynamics:

    (M+m)*xdd + m*l*cos(theta)*theta_dd - m*l*sin(theta)*theta_dot^2 = F
    theta_dd = (g*sin(theta) - xdd*cos(theta))/l
    xdd = (F + m*l*sin(theta)*theta_dot^2 - m*g*sin(theta)*cos(theta))
          / (M + m*sin(theta)^2)

First use a physically consistent prescribed theta trace
theta(t)=8deg*cos(2*pi*0.7*t) over 10s (zero initial angular rate) (also reverse sign), l=0.25m.
Derive xdd = (g*sin(theta)-l*theta_dd)/cos(theta) and F from the first
equation. This is a trajectory oracle of the coupled dynamics, not an
estimator-generated trace or a claim that ADELE follows this trajectory.
Its acceleration correlates with tilt. Include l=0.15 and 0.40m and a
lower amplitude 3deg trace, without changing acceptance thresholds.
Then independently integrate the full nonlinear equations with f64 RK4
(host time step <=0.1ms; repeat at half step and require trajectory
difference <=0.01deg at sample timestamps). M=1kg, m=1kg, l=0.25m;
initial theta=8deg, theta_dot=0, x=x_dot=0. Use a test-only truth-state
stabilizing feedback through F, not the ADELE PID:
desired xdd=(g*sin(theta)+l*(25*theta+10*theta_dot))/cos(theta)
on its non-singular domain; compute F from the above equations.
This yields theta_dd=-25*theta-10*theta_dot, a critically damped transient.
Mirror initial signs; evaluate 5s after initialization from true initial
orientation (static fixture before trajectory starts). No assumption that
this test feedback is a physically achievable motor controller.

Generate specific force independently at the IMU position
p_I=(x+h*sin(theta),h*cos(theta)) in world X/Z. Differentiate analytically:
a_I,X=xdd+h*cos(theta)*theta_dd-h*sin(theta)*theta_dot^2;
a_I,Z=-h*sin(theta)*theta_dd-h*cos(theta)*theta_dot^2.
Use h=0,0.10,0.25m; transform this world vector into body frame via
independent rotation matrix and add specific force from gravity. Gyro
truth is (0,theta_dot,0). Quantize input units separately. Use 416Hz and
deterministic jitter 1500..3500us. Record truth theta, theta_dot, xdd,
lever-arm contributions, raw specific force, estimator output, raw/effective
score, hint status, gyro-only time and eligibility. Use a fixed initial
orientation/settled reference before dynamic samples. For noisy variants
reuse S2 noise and seeds.

Run identical traces for no hint, exact IMU-point acceleration, valid
bounded-error hint (deterministic +/-0.005g per body component plus
noise, declared total bound 0.02g), stale/missing hint and command mismatch
(e.g. commanded acceleration wrong by 0.15g; mark uncertified or over bound).
An additional deliberately false confidence declaration must be documented
as an observability limitation, not assumed detectable. The numerical
oracle checks that correct compensation recovers gravity and the rigid-body
terms; no-hint cases report false-reference drift, rejection durations
and any timeout. Report pitch RMS/peak and state transitions for every
variant, not only surviving segments (after invalidation separately record
absence of usable estimates). For compensated cases where exact or bounded
hints satisfy gates, require the criteria in D3; document any actual
rejection and why rather than relabel a failed case inadmissible after
seeing results. Neither convergence nor control stability from D3 alone
certifies real stepper dynamics; SIM-00/bench qualification is required.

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
error over 60s without accelerometer correction. Internal Q40 component LSB is 9.09e-13 (about 5.21e-11 deg near unit
magnitude); public Q30 extraction is approximately 9.31e-10 per component
but never fed back. Per-step rounding, normalization and series truncation
still accumulate. At 2deg/s residual gyro error, gyro-only drift can reach
1deg in 500ms independently of numerical precision. This is incremental
and conditional: unknown pre-existing reference error and sampling-model
error must also be considered.
CORDIC output rounding <=0.5mdeg plus internal error; test <=2mdeg.
Fixed-point confidence is a discretized heuristic. Acceleration-dependent
error can exceed all numerical bounds and cannot be verified away.
The 416Hz timing target includes driver, PID and motor supervision.
Use bounded loops, inspect generated target code and count expensive
64/128-bit divides/sqrt paths. The Q40 revision increases computational cost;
retain the 250us target and measure it, rather than assuming either that
it is achievable or that it must be relaxed. Host wall time is not ESP32-S3 WCET. A failure
of R2 is a design/implementation issue, not permission to increase bounds
silently. Physical thresholds, motor polarity, IMU range and temperature
behavior remain bench-qualification items.

## 11. Review R1 disposition and gate

- O1: Q30 per-step rounding reproduced analytically; Q40 internal increments
  and state, bounded wide products; N5 threshold preserved.
- O2: bounded gyro-only eligible continuation replaces unconditional
  shutdown on accel loss. Explicit timeout/error budget, recovery, timing
  bridge and existing safety gates. Must be independently qualified.
- O3: interface reserves IMU-point acceleration hint and rigid lever arm;
  command-derived models remain untrusted until qualified. Optional generic
  compensation tested without making the generic crate motor-specific.
- O4: D3 independent coupled cart/pendulum trajectories added before
  production code, with compensated and uncompensated comparison.

These are revised design proposals, not closure or qualification evidence.
The amended state, timing and hint contracts require explicit maintainer
approval before ATT-02. R1 exploratory host arithmetic (not independent
qualification): isolated two-axis Q40 fifth-order recurrence with Q40
normalization over exactly 60s, both rate signs, compared to analytic
60 mdeg rotation; error 0.000296 mdeg at 500us and 0.000017 mdeg at
2404us (final 968us step). Full 3D N5, randomized/jitter cases, all
mutations and ESP timing remain unexecuted.

ATT-01 is a proposed design. Do not create the production crate, alter
existing controller contracts or start ATT-02 before maintainer approval.
At ATT-02..08 associate each implementation increment with tests, a
separate identifiable commit and a review gate. ATT-09 is independent
qualification with reproducible traces, exact candidate SHA, Q01..Q12,
mutation evidence, host and target builds. Keep PR in Draft; no merge.
