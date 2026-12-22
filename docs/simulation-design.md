# SIM-01 — Balance simulation design and acceptance contracts

Status: PROPOSED — independent design review and maintainer approval required.
Scope: design only. No simulator implementation, firmware change, hardware
access, or physical stability claim. Base: qualified main
f761102fe0a83441f28b4095d7e3a2819ab7762a. See the original plan restored from
PR #4. All numerical acceptance limits below are prospective; synthetic
fixtures are not measurements of Adele.

## 1. Purpose and model selection

The host-only MIT-licensed `balance-sim` Rust crate will be a reproducible
scientific instrument. Use std/f64, initially no external dependencies.
The three embedded crates remain integer-only, no_std, allocation-free and
unsafe-free. Production algorithms must be called, not duplicated.

| Candidate | Captures | Limit / decision |
| --- | --- | --- |
| Fixed-pivot inverted pendulum | gravity, angular inertia | analytical oracle, not the mobile robot |
| Force-driven cart-pole | translation and pitch coupling | external force has no direct reaction torque on body; oracle only |
| Nonlinear planar wheeled inverted pendulum | motor torque internal to wheel/body, rolling constraint | selected baseline |
| Planar model with phase-lag actuators and dissipation | commanded steps, actual rotor, torque limits | selected second fidelity level |
| Full spatial two-wheel system with slip/contact | yaw, roll, individual contacts | deferred unless evidence requires it |

Adele's primary unstable mode is longitudinal pitch. No claim is made for
turning, lateral stability, wheel lift, uneven ground, slip recovery or
collision. Baseline treats two identical wheels on a common axis, straight
motion, flat rigid ground and no longitudinal slip until the contact
constraint fails. Level 2 includes relative rotor friction, rolling
resistance, stepper torque and phase lag. Level 3 varies geometry, sensor
errors, perturbations and actuator parameters, but does not silently add yaw:
asymmetric wheel commands, friction or torque that violate straight motion
are outside this model; common-mode perturbations and longitudinal
centre-of-mass offset are supported. A future yaw model needs independent
wheel coordinates, track width, lateral inertia and contact laws.

References for comparison, not copied equations:
- K. Pathak, J. Franch, S. K. Agrawal, *Velocity and position control of a
  wheeled inverted pendulum by partial feedback linearization*, IEEE
  Transactions on Robotics 21(3), 505–513, 2005,
  https://doi.org/10.1109/TRO.2004.840905 (wheel torque and no-slip constraints).
- R. Tedrake, *Underactuated Robotics*, Acrobot and Cart-Pole,
  https://underactuated.mit.edu/acrobot.html (force-driven comparator).
- Analog Devices, TMC2209 data sheet rev. 1.09,
  https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.09.pdf
  (STEP/DIR, interpolation, chopper and standstill behavior).
- STMicroelectronics, LSM6DS33 data sheet DocID027423 Rev 4,
  https://www.mouser.com/datasheet/2/389/lsm6ds33-954967.pdf
  and application note AN4682 (ODR and filtering).
- Existing contracts: docs/attitude-design.md, docs/pid-design.md,
  crates/balance-control/README.md. They take precedence for actual APIs.

## 2. Coordinates, parameters and state

World W: right-handed X forward, Y left, Z up; gravity (0,0,-g).
Body B: origin O at wheel axle, axes coincident with W when upright.
Positive pitch theta is right-hand rotation about +Y (nose down), matching
ATT-00. R = Ry(theta) maps body vectors to world:
`[[cos,0,sin],[0,1,0],[-sin,0,cos]]`.
Wheel absolute rotation psi about +Y is positive for forward rolling:
x = r psi + constant. Rotor relative to stator/body angle phi = psi - theta.
Sensor S is right-handed; R_BS maps sensor to body, nominal mounting proper
signed permutation in ATT-00. Sensor offsets expressed in body coordinates.
No yaw state, no lateral motion. Angles internally unwrapped, radians, not
Euler pitch output outside the upright domain.

State q=(x,theta), qdot=(v,omega). Derived psi and angular rate v/r;
phi and relative speed v/r-omega. Actuator state includes commanded relative
angle, pulse count and phase, enable/hold state. Keep time and discrete
events separately. Use SI units throughout physics.

| Symbol | Definition / unit |
| --- | --- |
| m | body/stator mass excluding wheels and rotor masses, kg |
| mw | combined wheel/rotor translating mass, kg |
| Jw | sum of both absolute axial wheel/rotor inertias, kg m² (direct drive) |
| I | body pitch inertia about its own COM, kg m² |
| (a,0,l) | body COM offset from axle, m, l > 0 |
| r, width | common effective rolling radius, track width, m |
| g | positive gravitational acceleration, m/s² |
| c_x, c_theta, c_rel | translational N s/m, body/relative rotational N m s/rad damping |
| Froll | rolling resistance magnitude N |
| mu | nonnegative static friction coefficient |
| s_B | vector from axle to IMU, m |
| P_B | finite body contact envelope vertices, m |

Mass partition must be exclusive. Rotor inertia belongs to Jw only for direct
drive with rotor at wheel speed. No gear train in baseline. Geometry width
is metadata for later spatial models, not a factor in longitudinal dynamics.
I is about COM, not axle; C = I + m(a²+l²) uses parallel axes exactly once.
No actual masses, torque curves, friction or geometry inferred from prior
software tests. Require provenance per parameter: measured, datasheet,
synthetic, assumed interval. Unknown physical parameters stay unknown.
Reject nonfinite values, nonpositive m,mw,Jw,I,r,width,g,l, negative damping,
invalid contact geometry, invalid sensor mounting and nonpositive or
ill-conditioned mass matrix. Use finite positive scales, normalized
coupling rho=B/sqrt(A C), reject 1-rho² < 1e-8 (numerical conditioning guard,
not a physical criterion); check scaled determinant and finite RHS/results.
Configuration and runtime errors typed, never silently clamp a state.

## 3. Derivation from energy and virtual work

Define horizontal and vertical relative COM coordinates
p = a cos(theta) + l sin(theta), z = -a sin(theta) + l cos(theta).
dp/dtheta = z, dz/dtheta = -p.
COM position = (x+p,0,r+z), velocity = (v+z omega,0,-p omega).
Wheel centre velocities (v,0,0), angular velocities v/r.

T = 1/2 A v² + B v omega + 1/2 C omega²
U = mg z + constant
A = m + mw + Jw/r²
B = m z
C = I + m(a²+l²).

A [kg], B [kg m], C [kg m²]. For all angles,
A C-B² >= A I + m(a²+l²)(A-m) > 0 for admitted parameters.

Motor torque tau = tau_left + tau_right is positive on the wheels along +Y.
By action/reaction body receives -tau. Virtual work for internal pair:
delta W = tau delta(phi) = tau(delta x/r - delta theta).
Therefore generalized force (tau/r, -tau), not (tau/r,0).
Direct dissipation via relative torque tau_f = -c_rel(v/r-omega)
acts on the same pair; no double counting rotor drag.
Other losses use Qx = -c_x v - Froll tanh(v/v_eps) and
Qtheta = -c_theta omega; v_eps positive (smooth rolling resistance
approximation, no static stiction model).
External disturbances F [N] at axle, M [N m] about axle:
generalized forces (F,M); force off axle must add the appropriate moment.

Euler–Lagrange with dB/dtheta = -m p:
```text
[A B] [xdd    ] = [ (tau+tau_f)/r + Qx + F + m p omega² ]
[B C] [thetadd]   [ -(tau+tau_f) + Qtheta + M + m g p   ]
```
Solve symmetric system for both accelerations using scaled arithmetic or
factorization; check residual. No independent integration of wheel position.
For a=0, theta=0 and velocities=0, equilibrium without torque is exact.
The displaced COM static gravity equilibrium is p=0, z>0 (upright unstable),
not necessarily theta=0. Locked-axle external pivot oracle:
C thetadd = mg p + applied body torque; use only for separate fixture,
not a substitute for free wheels.

Energy E=T+U gives the independent power check:
```text
dE/dt = tau (v/r-omega) - c_rel (v/r-omega)^2
        - c_x v² - Froll v tanh(v/v_eps) - c_theta omega² + F v + M omega
```
Conserve E when all torque, losses and external loads vanish. Translation
momentum A v+B omega is conserved when net generalized x force is zero
(rolling constraint included). With a=0 and small theta, unforced
linearization gives theta_ddot = lambda² theta,
lambda² = A m g l/(A C-(m l)²) > 0; analytic growing/decaying solution.
Horizontal acceleration = -(m l/A) theta_ddot in this limit.

### Rolling and termination

Assume flat ground, axle height r constant. Required total vertical contact
force N = (m+mw)g + m(-p thetadd - z omega²), no external vertical force.
Required net tangential contact force H =
(m+mw)xdd + m(z thetadd - p omega²) - F.
Here Qx's damping/resistance is represented as equivalent ground loss,
included in net H, not subtracted as an additional external axle force.
Qtheta is equivalent ground/body dissipative moment; the aggregate contact
check is necessary, not sufficient for a detailed distributed contact law.
Use symmetric load split only in planar domain. When N <= 0 or abs(H) > mu N,
terminate as unsupported contact (not a successful balance, not a modeled
slip trajectory). Use independently computed contact residuals for tests.
A rigid body vertex b contacts ground when r+(R b)_z <= 0.
Require a supplied envelope, nonpenetrating initial state, and stop on first
contact or configured pre-contact pitch guard, whichever occurs first.
No post-impact data; do not identify collision parameters. No assumed real
robot fall angle. Out-of-domain geometry, contact or numerical failure are
distinguished from controller fault and ordinary completed trajectories.

## 4. Actuator contract

Inputs: two signed integer step pulses/s from `VelocityCommand`,
configured polarity per wheel normalized to forward relative rotation.
Positive pitch must eventually request forward wheel movement, but
`balance-control` law has negative measured-error sign: choose and explicitly
test adapter polarity (including motor_sign=-1 for forward-positive
synthetic mapping, not wiring claim). No protocol UART simulation.

Full steps/revolution Nf, input microsteps/full step u, step increment
2*pi/(Nf*u). Track commanded relative mechanical position from executed pulse
counts, not elapsed controller calls; direction change does not reset
position. Use deterministic phase accumulation with fractional remainder
and exact integer event times (error <= one scheduler tick); no extra pulse
on hold, reversal or disable. Internal 256-way interpolation does not
multiply external mechanical travel. Model ideal mode as a prescribed
relative speed constraint only while acceleration and reaction torque are
feasible; report incompatible constraint rather than inject unbounded
torque. First full dynamic reference uses torque, not velocity substitution.

For two-phase motor with Nf divisible by 4, electrical cycles per mechanical
turn n=Nf/4. Use unwrapped phi_cmd and phi with
delta_e = n (phi_cmd-phi), tau_i = T_available(abs(phi_dot), mode, I, V)
sin(delta_e). This is a reduced phase torque law, restoring for small lag,
not a detailed current/chopper model. Electrical phase origin initialized
at mechanical position only on explicit synchronized initialization; do not
reset phase every sample or pretend lost steps are recovered. Bound torque
by a supplied nonnegative piecewise-linear curve and current/voltage/mode
configuration; endpoint extrapolation forbidden (outside curve -> explicit
out-of-domain or zero torque, selected and recorded). Synthetic envelopes
not claimed as NEMA17 characteristics. No universal linear scaling of
torque with supply or current; curve indexed by configuration. Distinguish
mechanical actual speed, electrical command speed and available torque.
Model transient electrical current only if later data require it.

Relative phase beyond +/-pi/2 signals reduced-model loss-of-lock warning,
not proof of physical stall. Track unwrapped electrical cycle slip,
command-vs-actual displacement, persistent loss and optional explicit
re-synchronization rule; do not snap real rotor state to command. Report
jam as separate constraint fixture with derived reaction, not arbitrary
zero velocity. Relative rotor immobilization means phi_dot=0, not v=0;
mechanically anchored wheels mean psi_dot=0 and x fixed. Zero STEP while
energized holds commanded phase; moving rotor can see restoring torque.
Disabled: electromagnetic torque zero; residual passive drag separately
configured. Freewheel: zero electromagnetic torque and explicitly selected
passive drag. TMC2209 modes/hold current are scenario inputs with documented
data or assumptions. Unequal torque between wheels is out-of-domain for
strictly straight plant unless an explicit external yaw constraint is
declared; default common-mode identical wheels. Actuator adapter must
enforce configured frequency and acceleration envelope, report clipping,
never silently renew a stale command.

## 5. Numerical and timing contract

First implementation fixed-maximum-step RK4 on (x,theta,v,omega), with
actuator continuous terms evaluated at all stages. Euler explicit and
symplectic/semi-implicit Euler are comparators, not the accuracy oracle;
naive Euler drifts with unstable dynamics and conservative oscillations,
semi-implicit energy behavior for separable Hamiltonians does not imply
symplecticity for this coupled mass matrix. RK4 is not energy preserving;
measure drift and convergence rather than claim long-term invariants.
Use independent higher-order/adaptive integration or independently derived
reference with materially tighter tolerances for oracle. No adaptive
production dependency initially. Start max step h=100 us, compare 100,50,25,
12.5 us away from nonsmooth events. Choose smaller h when stiffness or
acceptance requires it; never equate h to IMU/control period. Event
boundaries split integration, no stepping across a discontinuity with
one set of forces. Locate contact/guard crossings with bracketed refinement;
check intermediate stages or bounded substeps for crossing-and-return,
declare unresolved event if not proven within tolerance. Reject nonfinite,
unbounded integration counts and invalid event/time arithmetic.

Event priority at same timestamp:
1. advance to timestamp using previous inputs; evaluate termination and
   independent motor inhibit/watchdog (expiry strictness from production);
2. apply scheduled external disturbance/driver changes and STEP edges
   already authorized by earlier commands; sample right-continuous state
   after disturbance, no impulse unless explicit event model;
3. acquire IMU once; timestamp is acquisition, not delivery;
4. deliver available samples in ordered queue, run production callback at
   entry/intermediate/final simulated clock readings;
5. expose result only at completion, transport delay then apply if still
   authorized; inhibit wins equal-time conflicts. A new demand cannot
   authorize an edge retroactively. Define pulse restart/phase at boundary;
6. log with explicit event kind and time.

Use integer nanosecond event time; production receives checked monotonic
microseconds by floor, handle coincident/duplicate timestamps per actual API.
Generate periodic deadlines from rational period n*1e9/f, floor each,
not repeated rounding; 416 Hz produces 2403/2404 us intervals. Time of
IMU acquisition, delivery, estimator/control, watchdog and command
application separately configurable. Simulated algorithm duration 109 us
nominal observation, not WCET; preserve 250 us deadlines and exact
precedence from balance-control README. Clock callback returns monotonic
elapsed stage times, not constant entry time. Simulation watchdog independent
from sample arrivals, expires queued demand as appropriate. Actual host
execution duration is performance metric, not simulated time.
No future facts available to controller; scheduler owns plant and event
queues. Latency and jitter seeded; no negative delay. Drop/missing samples
explicit with no interpolation using future data. Disarmed observations,
stationary initialization with synthetic immobilization evidence,
reference-ready 200 ms, first-cycle zero, fault latch, explicit reset,
gyro-only opt-in default off all via production lifecycle. Synthetic
authorization is not real hardware authorization.

## 6. IMU forward model and observation boundary

Axle acceleration aO_W=(xdd,0,0). With s_B fixed, angular velocity
omega_B=(0,omega,0), alpha_B=(0,thetadd,0):
aI_B=R^T aO_W + alpha_B cross s_B +
omega_B cross (omega_B cross s_B).
f_S = R_BS^T (aI_B - R^T g_W).
gyro_S=R_BS^T omega_B.
At rest upright, aligned sensor f=(0,0,+g), gyro=0. At static positive
pitch f/g=(-sin theta,0,cos theta). For s_B=(0,0,h), tangential
component +h thetadd along X and centripetal -h omega² along Z.
Do not pass plant true acceleration as acceleration hint; default no aid.
Future causal command-model hints only with independently justified
error and provenance and existing estimator policy.

Separate analog/misalignment, scale, bias, stochastic noise and slow drift,
optional causal first-order filter (time constant supplied, not asserted
exact LSM6DS33 transfer), quantize, saturate, deliver. Calibrate only
through existing interfaces; sensor noise independent stream per axis
and process. Mounting transform physical truth may differ from calibrated
user setting; never feed the true hidden transform to controller.
Enable six-axis output including noise and cross-axis errors; no artificial
roll/yaw plant dynamics. Reference g0=9.80665 m/s² for micro-g conversion
(distinguish configurable local g). Gyro rad/s to mdeg/s via 180000/pi.
Raw quantizer scales are rational datasheet or explicitly synthetic,
ties away from zero, signed code limits, then physical-unit conversion
to production i32, explicit validity/saturation. Prevent overflow and
nonfinite conversion. Raw full-scale flags independent of physical API
range (accel +/-16e6 ug, gyro +/-2e6 mdeg/s); reject values beyond API
rather than wrap. Tests separate analog error, raw quantization and
integer conversion. Nominal ODR 416Hz consistent with LSM6DS33 high
performance; bandwidth/scale/filter setting from actual documented
configuration or labeled synthetic, no fabricated real noise parameters.

## 7. Software boundaries and reproducibility

Modules: config/provenance, mechanics, actuator, integrator,
sensor, scheduler, control_adapter, analysis/export, identify,
scenarios/CLI. Plant truth not in observer/controller or identifier public
input types. Control adapter depends on real `EstimatedBalanceController`,
`AttitudeEstimator` through wrapper, `pid-core` via production law; no
duplicate PID or direct angle injection in closed-loop qualification.
Watchdog and inhibition via real contracts, not merely debug logs.
Controller gets only coherent inertial sample, monotonic clock, known
config and real lifecycle assertions. Identifier gets timestamped
observations, issued commands, known fixture constraints and calibrated
metadata, not truth arrays or hidden parameter seed. Input and output
types split visibly; tests inspect dependency direction and use two
different truth plants yielding identical observation prefixes.

Host library plus CLI; versioned schema; canonical SI parameter fields,
finite validation, explicit defaults and provenance, sorted event IDs,
stable CSV columns and machine-readable summary. Record simulator git SHA,
Cargo.lock, toolchain, target, every parameter, seed and stream assignment,
scenario role and integration step. Deterministic documented PRNG algorithm
with fixed test vectors, no system randomness, deterministic serial event
order. Identical replay on same build/target must be byte-identical.
Cross-target trig/floating differences expected; compare within declared
numeric tolerances and event classification, not bit equality. Require
canonical rounding and finite serialization. Separate development,
gain-search, future learning and held-out qualification scenario IDs/seeds.
Analysis can see truth; export labels truth versus observation. CSV:
time, x/v/theta/omega truth, estimator pitch/rate, six IMU axes, gain
rationals and available PID terms, demand and executed pulses, actual rotor
positions, torque, saturation, supervision events, contact and loss.
If production diagnostic API cannot expose a term, log unavailable and
review interface separately; never fabricate it or modify qualified code
silently. Host crate excluded from no_std target builds.

## 8. Identification: what is observable?

Stationary multi-orientation observations constrain gravity direction,
sensor offsets/scale and gyro bias (with sufficient known orientations);
not mass, body inertia, wheel inertia or torque. Unknown mounting and COM
offset can confound inferred tilt; separate sensor calibration first.
With free rolling and unforced a=0 plant, small-angle growth measures
lambda², not individual masses. Fixed axle gravity fall measures
m g l/C; finite angles can additionally reveal COM direction a/l under
known mounting, not identify m and C separately. Lever-arm accelerations
are informative only when sensor offset, frame and acceleration estimates
are sufficiently known. Gyro provides angular rate, accel specific force
not absolute acceleration in an unknown attitude. No wheel encoder means
STEP commands do not observe v, phi or tau.

Structural invariance: scale m,mw,Jw,I, all torque limits and applied
forces, damping and rolling-force scale by common k>0, with geometry,
g and mu fixed. A,B,C and RHS scale by k; accelerations and all ideal IMU
observations unchanged, as do phase dynamics and contact ratio H/N.
Absolute mass/inertia/torque scale cannot be recovered from such data.
Known calibrated external force or torque or independent mass could break
this ambiguity; mere commanded step sequence does not. Additional
identifiable combinations under specific experiments must be checked, not
assumed. Examples use two scaled synthetic plants and near-confounded
parameters. For fixed-axle tests externally fixed x; for wheels electrically
held, relative phi target fixed with finite torque; driver disabled zero
electromagnetic torque; these are distinct boundary conditions.

SIM-09 progression: calibrated static poses; free/held/anchored falls
both signs until pre-impact; virtual bounded motor excitation; estimate
dimensionless combinations or ratios using bounded nonlinear least squares,
report residuals and rank/singular values of scaled sensitivity matrix.
Use multiple initial guesses and profile/interval checks, not rank alone;
do not assign confidence interval with unspecified noise likelihood.
Detect lack of excitation, ill conditioning, nonunique solutions,
out-of-model data, nonconvergence and successful identifiable estimate.
Absolute parameters require justified prior/instrumentation, clearly
labeled; avoid inverse crime using independent solver/model mismatch,
noise and held-out trajectories. No physical excitation authorized.
Compare predictive angle/rate/accel on unseen observations and PID
candidate performance with nominal and identified models, no hidden truth
as future adaptive gains input.

## 9. Prospective quantitative acceptance and reference fixtures

Separate engineering targets from physical qualification. All thresholds
below proposed before implementation; reviewer may request revision before
SIM-02. Use named fixtures, immutable manifest, independently derived
oracles and dimensionally scaled metrics. Failure to meet any applicable
threshold is FAIL, missing oracle/data is BLOCKED, never PASS by omission.
Actual Adele parameters and safety limits absent; no real gains or
stability certification. Numerical fixtures use synthetic parameters only:

F1: m=2 kg, mw=0.5 kg, Jw=0.001 kg m², I=0.03 kg m²,
l=0.15 m, a=0, r=0.05 m, width=0.25 m, g=9.80665 m/s².
Ideal damping zero; mu=1; IMU s=(0,0,0.1)m; box body envelope
x=+/-0.04 m, z=0.02..0.25 m, synthetic pre-contact guard 60 deg.
F2: F1 with a=0.02 m, damping c_x=0.2 N s/m, c_theta=0.01,
c_rel=0.005 N m s/rad, Froll=0.1 N, v_eps=0.01 m/s.
Synthetic actuator index Nf=200,u=16, torque per wheel 0.3 N m at
0 rad/s, 0.15 at 10 rad/s, 0 at 30 rad/s; no extrapolation; synthetic
zero-bias sensor scale and ideal quantizer first, noise fixture separately.
F3: F1 scaled by k=2, all force/torque/inertia/mass/loss scales.
F4: independent locked axle pivot and nonlinear unforced mobile trajectory
from independent equations/solver, same geometry but oracle must not link
production mechanics. Reference compare horizons stop before contact.
Threshold notation absolute |error| unless stated; use SI and normalized
scales 1 m, 1 rad, 1 m/s, 1 rad/s, 1 J, 1 N or 1 N m where relevant.

| ID | Frozen proposed test/acceptance |
| --- | --- |
| M1 | F1 equilibrium xdd and thetadd <=1e-12 SI; translation v=0.1, omega=theta=0 remains exact within 1e-10 over 1 s. F2 tilted equilibrium p=0, v=omega=0 with no input -> same acceleration limit. |
| M2 | 10,000 seeded admissible (theta,v,omega,tau) cases across theta +/-0.9 rad, v +/-0.5 m/s, omega +/-4 rad/s, tau +/-0.6 N m; symmetric mass and independent Newton–Euler residual <=1e-10 times max(1, RHS scale) per equation; reject invalid configurations and nonfinite states. RHS tests do not imply feasible contact. |
| M3 | F1 unforced theta=+/-1e-5 rad, omega=0, v=0; compare small-angle analytic solution over 0.1 s, relative theta error <=1e-5 and increasing abs(theta). F4 nonlinear trajectories positive/negative 0.05 and 0.5 rad through first event; mirror symmetric within 1e-8 SI. |
| M4 | F1 smooth unforced 0.2 s, theta=0.05, v=0.1, omega=0.1: absolute energy drift <=1e-8 J, generalized x momentum drift <=1e-8 kg m/s. F2 with no input, analogous interval, energy nonincrease within 1e-10 J/accepted step; power integral residual <=1e-7 J. |
| M5 | Contact and body event sign tests: initial invalid, exactly touching at t=0, crossing at known root, no post-event trajectory; event time within 1 us of independent reference and contact residual within 1e-5 m for body vertex, or 1e-4 N for force threshold. No false successful balance after constraint break. |
| A1 | Pulse count matches independent rational accumulator at each event (zero integer error); phase travel per external pulse 2*pi/(Nf*u), continuous commanded angle error <=1e-10 rad for up to 100,000 pulses; DIR reversal, hold, enable and resolution tested. |
| A2 | Torque sign and reaction-pair power residual <=1e-10 N m or W; abs(tau_i) <= envelope +1e-12 N m; no artificial ideal speed when torque infeasible. Phase crossing, cycle slip, hold, disabled and freewheel classifications exact for deterministic synthetic fixtures. |
| N1 | Smooth F1 and F2 trajectories step 100/50/25/12.5 us plus coarse 2/1/0.5 ms diagnostic convergence. Before roundoff dominates and away from discontinuities, RK4 observed order >=3.5 across coarse levels; at selected h, max state discrepancy <=1e-6 each SI component against independently converged reference (reference uncertainty <=1e-8). Test stiffness/envelope extremes; refuse unsupported h or reduce explicitly. |
| N2 | 60 s unforced upright translation and bounded fixed-pivot oscillation oracle; finite states, max energy drift <=1e-6 J in conservative fixture, no unexpected events. Unstable falls end on events, not artificially integrated 60 s. |
| S1 | Ideal analytical static pitch, pure axle acceleration, pure angular acceleration, pure centripetal and combined offset/rotation cases: f and gyro error <=1e-9 SI before quantization; transform all 24 proper mounting permutations. |
| S2 | Half-LSB quantizer bound before clipping, documented ties away from zero, independently calculated integer conversion within one physical-unit LSB of raw-scale result; exact validity and saturation flags. Replay noise seed exact; synthetic zero-mean noise 100,000 draws mean within 5 sigma/sqrt(N), variance within 3% of configured variance for normal model; zero noise exactly zero. |
| T1 | Event timestamps and precedence exact integer comparison for 10,000 periods including 416 Hz, 208 Hz and admissible 833 Hz, jitter, transport latency, drops, invalid data, watchdog expiration and simultaneous events; no future information or late demand applied. Test nominal 109 us, deadline exact boundary, boundary+1 us separately. |
| C1 | Actual historical debug/release tests, fmt, strict clippy/rustdoc, RISC-V and ESP32-S3 checks pass unchanged. No plant state reaches control adapter or identifier. Fault, arming, first-zero and disarm match documented production lifecycle exactly; stage clock monotonic. |
| C2 | Synthetic nominal F1 with initialized stationary fixture, ideal and dynamic motors separately, start at +/-2 deg with zero rates at release, 10 s horizon: seek PD gains representable as production rationals; hold-out positive/negative 1.5 and 2.5 deg, peak <=10 deg, after 2 s absolute pitch <=1 deg and RMS <=0.5 deg, no fall/contact/fault; position abs(x-x0)<=1 m; report nonzero drift separately (pitch control is not position control). No guarantee feasible. |
| C3 | Report command saturation fraction, effort integral (steps/s)^2 s, peak displacement, settle defined as staying inside 1 deg to horizon; nominal acceptance saturation fraction <=10%, no deadline faults. Compare PD and PID with same held-out manifest, no requirement PID wins. |
| R1 | Common-mode variations m, I, l, mw, Jw separately +/-20%, torque envelope -20%, delay 109/200 us and 0/1 dropped sample, with validated configurations; each one-factor case must be classified, and target robust subset (m,I,l individually +/-10%, other nominal, +/-1.5 deg) passes C2; factorial stress cases report full coverage and failures without claiming universal robust domain. |
| R2 | Inject synthetic F=+/-0.1 N for 0.1 s at t=4 s in F1 nominal, no fall/fault/contact, return within 1 deg in <=2 s; stronger perturbation/out-of-domain and missing sample trains classify correctly, inhibit per production policy. |
| I1 | F1 vs F3 ideal observations agree <=1e-8 SI over 0.2 s identical initial state/normalized drives; algorithm must report scale ambiguity, not unique absolute mass. Jacobian relative singular threshold 1e-6 after scaling; verify rank result with exact invariance/profile, insufficient excitation and noise cases. |
| I2 | Fixed-axle fixture identifiable beta=mgl/C, noiseless calibrated gyro fall +/-0.05 and +/-0.15 rad pre-impact: estimate beta relative error <=1%, independent solver data; noisy synthetic sigma_gyro=0.002 rad/s and sigma_acc=0.02 m/s², 20 distinct seeds, median relative error <=5%, at least 18/20 <=10% or correctly reject insufficient information (report acceptance count; at least 15/20 must yield <=10% error). Never infer absolute m/C separately. |
| I3 | Held-out falls +/-0.1 and +/-0.2 rad for 0.2 s, independent data, nominal beta deliberately +20% wrong: identified prediction angular RMSE <=0.01 rad, gyro RMSE <=0.05 rad/s, accel RMSE <=0.2 m/s², angular RMSE at least 20% lower than nominal on accepted noiseless cases. Report analogous noisy/mismatch outcomes and abstentions. Mobile active identification only for parameter combinations whose identifiability is demonstrated; pre-register extra fixture-specific thresholds before using results. |
| D1 | Same executable/config/seed replay CSV and summary byte-identical; independent oracles, role-separated seeds, mutation detection for all mandated sign/reaction/inertia/accel/time/saturation/limit/truth/ambiguity defects. |

C2/R1/R2 are proposed synthetic development targets, not claims of achieved
balance; if infeasible under production control and synthetic actuator,
report failure and investigate model/controller domains with independent
review prior to any threshold revision. Tests using ideal feedback truth
can be mechanics diagnostics only, not C2. I2/I3 deliberately restrict first
identification target to an observable ratio; mobile identification needs
its own sensitivity and validation contract before experiments. A synthetic
contact limit may reject some trajectories; compare only common valid
prefix for numeric tests and explicitly compare termination separately.
No qualifying real-robot thresholds can be fixed without measured geometry,
motor envelope, sensor calibration and safety envelope; label these BLOCKED
for physical transfer, not software acceptance waived.

## 10. Stage gates and independent review

SIM-02 implements mechanics and fixtures M1–M5, SIM-03 actuators A1–A2,
SIM-04 integration N1–N2/T1 scheduler components, SIM-05 S1–S2,
SIM-06 T1/C1 production adapter, SIM-07 C2–C3 gain search, SIM-08 R1–R2
robustness, SIM-09 I1–I3 identification and prediction, SIM-10 independent
qualification Q01–Q14 including D1, historical tests and host/embedded CI.
No work beyond current gate without approval. Each stage has its own commit,
test evidence and remaining limitations. Gain adaptation interface uses
existing approved PID transition API; no neural model.

For SIM-01 independent reviewer: derive mass matrix, gravity and torque
vector without consulting implementation (none exists); derive power and
contact force separately; check sign against ATT-00 and motor command
units; check actuator relative angle/phase, IMU lever-arm and conversion,
scheduler causality and actual deadlines; challenge no-slip domain and
identifiability invariance; review all prospective thresholds and fixtures
for consistency, feasibility, independence and measurable definitions.
Return PASS/FAIL/BLOCKED per topic with blocking issues and proposed
criteria changes before coding. No IDLab, flash or motor operation is
required or authorized for SIM-01; later physical transfer is separate.
