# SIM-01 — Balance simulation design and acceptance contracts

Status: PROPOSED R2 — independent SIM-01-R1 PASS with reserves at 02f78fe; four major and three minor observations addressed below; differential review and maintainer approval required.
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
resistance, stepper torque, electromagnetic damping and phase lag. Level 3 varies geometry, sensor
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
  https://www.pololu.com/file/0J1087/LSM6DS33.pdf
  and AN4682 https://www.pololu.com/file/0J1088/LSM6DS33-AN4682.pdf
  (ODR and filtering).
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
turn n=Nf/4. Use unwrapped phi_cmd and phi with delta_e=n(phi_cmd-phi).
For each enabled wheel define T=min(T_rotor(abs(phi_dot)),
T_command(abs(phi_cmd_dot))) from separately supplied nonnegative curves
indexed by mode, current and voltage. Commanded electrical frequency is
n*abs(phi_cmd_dot)/(2*pi); the command curve must account for it, even
with a stalled rotor. The reduced electromagnetic torque is
clamp(T*sin(delta_e) - c_em_i*(phi_dot-phi_cmd_dot), -T, +T), where
c_em_i>=0 in N m s/rad is an effective damping coefficient relative to the
moving field (synthetic or measured under a specified model). phi_cmd_dot
is the causal executed, slew-limited rate of the commanded phase envelope,
not an unslewed requested rate, not actual rotor speed, and not a derivative
of discontinuous discrete step counts. At a STEP event phi_cmd advances
by its discrete increment; use the current authorized phase-envelope rate
for the damping term between events. Hold has phi_cmd_dot=0. Sum the two
torques into tau in section 3; do not also count c_em in passive c_rel.
At synchronized co-rotation the damping term is zero; at stationary hold
it damps rotor motion. With enable off the electromagnetic term vanishes.
The unclipped damping force opposes relative field/rotor motion; its power
in that relative coordinate is -c_em_i*(phi_dot-phi_cmd_dot)^2, not a pure
mechanical-energy sink when the field is driven. Do not double-count the
speed-dependent torque envelope as an additional absolute drag. This is a
reduced phase torque law, restoring for small lag, not a detailed
current/chopper model. Only unsaturated local linearization has the stated
linear damping coefficient; do not infer global damping or actual TMC2209
behavior. Electrical phase origin initialized
at mechanical position only on explicit synchronized initialization; do not
reset phase every sample or pretend lost steps are recovered. Bound torque
by the two supplied nonnegative piecewise-linear envelopes and configuration;
endpoint extrapolation forbidden (outside either curve -> explicit
out-of-domain or zero torque, selected and recorded). Synthetic envelopes
not claimed as NEMA17 characteristics. No universal linear scaling of
torque with supply or current; curve indexed by configuration. Distinguish
mechanical actual speed, electrical command speed and available torque.
Model transient electrical current only if later data require it.

Relative phase abs(delta_e)>pi/2 signals a reduced-model warning, cleared
only at abs(delta_e)<=pi/2; continuous warning >=10 ms is a persistent-loss
classification. A cycle slip is a crossing of +/-pi from the initial
synchronized electrical well (track floor((delta_e+pi)/(2*pi)) and signed
crossings, including reverse crossings); boundary convention is half-open
[-pi,pi). Latch any slip or persistent loss until explicit disarm/reset
with independently established synchronized reinitialization. No automatic
resynchronization in SIM-00, no reset to commanded mechanical state.
These are synthetic detection contracts, not actual TMC2209 stall telemetry.
Jam is a separate imposed constraint phi_dot=0 with computed reaction,
not an inferred fault or arbitrary zero velocity. At a commanded rate
>=1 rad/s and constrained abs(phi_dot)<0.01 rad/s for >=10 ms, record
jam/command mismatch in that fixture (no hardware diagnostic claim). Relative rotor immobilization means phi_dot=0, not v=0;
mechanically anchored wheels mean psi_dot=0 and x fixed. Zero STEP while
energized holds commanded phase; moving rotor can see restoring torque.
Disabled: electromagnetic torque zero; residual passive drag separately
configured. Freewheel: zero electromagnetic torque and explicitly selected
passive drag. Real hybrid motors may retain periodic detent torque and
Coulomb friction; F1 and F4 explicitly exclude them for analytic oracles,
not a claim about disabled motors. Level-2 sensitivity fixture adds per-wheel
passive torque -Td*sin(Nf*phi+phase0)-Tc*tanh(phi_dot/v_eps_rot), with
Td=0.03 N m, Tc=0.005 N m, phase0=0, v_eps_rot=0.01 rad/s, synthetic only.
This term acts on the wheel/body pair even with driver off, with stored
potential Td/Nf*(1-cos(Nf*phi+phase0)) and nonpositive friction power;
this synthetic fundamental has Nf stable detent positions per mechanical
revolution (200 for the 200-full-step example, not n=50 electrical cycles).
Actual detent waveform, harmonics and phase need motor-specific evidence.
Include the potential in energy checks only when enabled in the fixture. Compare
pre-impact falls with and without these effects; SIM-09 must not fit an
ideal gravity-only ratio to real data without bounding detent/friction bias.
TMC2209 modes/hold current are scenario inputs with documented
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
one set of forces. Locate zero crossings and piecewise-linear envelope
knots in both actual and commanded relative speeds, phase-warning/slip
thresholds and saturation transitions; restart integration at each event.
Convergence order is tested on smooth segments only; whole-trajectory
accuracy and event time remain required at nonsmooth crossings. Locate contact/guard crossings with bracketed refinement;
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
queues. Serialize all API calls on EstimatedBalanceController: a synchronous
update may advance its private clock to completion, so never call watchdog
with an earlier timestamp mid-update (ClockRegression). Model independent
motor inhibition outside that object as a causal scheduler event, using
last accepted authorized anchor, episode origin and existing strictness.
If expiry occurs during update, inhibit at expiry, suppress any pending
command, then invoke wrapper watchdog at completion or later on the same
monotonic clock and latch abort/inhibit even if the internal cycle advanced
its anchor. Never resurrect demand without explicit reset/initialization.
Test expiry mid-cycle, equality, next tick and unchanged no-expiry path.
No claim of asynchronous preemption by the production API. Latency and jitter seeded; no negative delay. Drop/missing samples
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
AN4682 documents high-performance filter options at 416 Hz (gyro 135.9 Hz,
accelerometer analog 200 Hz, LPF1 742 Hz under corresponding settings);
configuration-dependent figures, not a transfer function. Synthetic first-order
stand-ins use fc=135.9 Hz gyro and 200 Hz accel separately, tau=1/(2*pi*fc),
with continuous causal filter state integrated before acquisition. Compare
unfiltered and filtered traces, no asserted equivalence to real hardware.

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
silently. Host crate is a workspace member. Update CI at the stage adding the crate:
workspace host tests/clippy/doc include balance-sim; RISC-V and Xtensa jobs
explicitly select -p pid-core -p attitude-estimator -p balance-control
(including applicable existing features, debug/release and build-std flags),
never --workspace for embedded targets. Preserve existing embedded gates,
not the literal old CLI selector. Verify CI diffs and all target jobs.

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
this ambiguity; mere commanded step sequence does not. Even with calibrated
absolute torque, at fixed r and known geometry of the sensor, mechanics
before contact depend on only A, ml, ma, C (and modeled loss parameters).
For a=0, CE1 m=2,mw=0.7,Jw=0.0005,I=0.03,l=0.15 and CE2
m=1.5,mw=1,Jw=0.001,I=0.015,l=0.20 have the same A=2.9, ml=0.3,
C=0.075 as F1. Their inertial trajectories coincide under identical known
excitation until a contact event, but contact forces need not coincide.
Thus individual m,mw,Jw,I,l are not identifiable even with known torque
in the interior no-slip model. With unknown torque scale, candidate ratios
C/(ml), A/(ml), a/l (if mount known) can be explored under sufficient
excitation; no blanket claim of identifiability. At fixed axle h=C/(ml)
IMU longitudinal acceleration cancels the leading gravity term for small
angles; F1 h=0.25 m. Independent weighing, geometry/CG measurement,
calibrated torque or wheel observation can constrain different ambiguities;
justify each and do not assume STEP provides actual wheel speed. Examples use two scaled synthetic plants and near-confounded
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

## 9. Closed-loop control contract (R1)

### Local stability versus finite-duration balance

At upright a=0, for an ideal feasible relative-speed constraint, substitute
x=r(phi+theta) into the linearized mechanical equations and eliminate tau:
D theta_ddot + E phi_ddot = G theta, where
D=A*r²+2*B*r+C, E=r*(A*r+B), G=m*g*l, B=ml at upright.
For positive forward demand phi_dot=Kp*theta+Kd*theta_dot+Ki*integral(theta),
the characteristic equation in pitch is
(D+E*Kd)s²+E*Kp*s+(E*Ki-G)=0.
Here gains are in relative rad/s per rad, rad/s per rad/s and rad/s per
rad*s, respectively, not the production integer units. Convert using
(Nf*u/(2*pi))/(180000/pi) steps/s per mdeg with the corresponding
time units, then evaluate the exact representable rational gains.

F1: D=0.11225 kg m², E=0.02225 kg m², G=2.941995 N m.
With Ki=0, Kp,Kd>=0, one real pole is positive: PD cannot provide
asymptotic pitch stability for this ideal speed-input model regardless
of positive gains. PD remains a negative control and transient comparator,
not a baseline candidate. Reversed motor polarity is an error, not
a way to tune the derivative algebraic loop. With Kp>0, Ki>G/E
(approximately 132.22 s^-2), ideal continuous pitch poles are stable
under perfect attitude observation. This is necessary for that simplified
model, not sufficiency for discrete control, saturation, step quantization,
delay or the actual phase-torque model. Under the independent review's
low-frequency accelerometer-dominated planar idealization, translation
changes the apparent pitch and the corresponding condition becomes
Ki>G/(A*r²), about 405.79 s^-2 for F1. This is a diagnostic approximation,
not a universal gain constraint or substitute for the sampled-data
modal analysis of the actual estimator/filter and coupled plant.
For the undamped continuous phase-spring model, the dynamic linearization
has zero trace (sum of poles zero); no strictly stable non-neutral modes
with only neutral remaining modes. This statement excludes estimator,
sample/hold and delay dynamics; finite sweeps do not prove all digital
gains impossible. F6 adds explicit effective electromagnetic damping relative to the
commanded moving field, with parameter sensitivity and no claim that
real motors have that value. Re-derive the local matrix with the R2
relative-rate term; the trace argument at zero damping is unchanged.

For each selected PID and each actuator mode construct a smooth local
sampled-data linear surrogate of the actual causal chain (plant, active
actuator state, unsaturated PID with actual sample period, applicable
estimator/filter near upright, command hold and actual nominal latency).
Document the linearization, state reduction, delay realization and
approximations; cross-check independent finite-difference Jacobian on the
smooth surrogate, relative error <=1e-5 on nonzero scaled entries and
absolute <=1e-8 on normalized zero entries. Integer rounding, quantization
and slew switching are tested separately by the real production loop.
Require all non-neutral poles strictly inside the unit circle with
abs(z)<=exp(-0.2*T) (decay rate at least 0.2/s); report eigenvalues,
conditioning and sensitivity to perturbations. Neutral translation and
constant velocity modes (integrator/translation Jordan chain possible)
are declared explicitly, not deleted without derivation. They do not
establish full-state asymptotic stability. Reject any additional unstable
or unexplained neutral mode. PD negative control must fail the ideal
pitch pole criterion even if it passes short time trajectory targets.
Finite duration checks complement, never replace, modal acceptance.

### Longitudinal motion and future interfaces

Baseline is one-axis pitch stabilization, not station keeping. With only
an IMU and open-loop STEP, actual velocity is not independently measured;
neither an outer velocity loop using truth nor a silently trusted STEP
speed estimator is permitted. Log peak displacement, terminal velocity
and drift. C2 judges angular stability and its modal criterion, not
station keeping or an arbitrary motion envelope for an uncontrolled
neutral mode. Motion is a mandatory separate characterization, never a
reason to classify angular stability as full-state stability. For each
frozen fixture gain set, run 48 additional diagnostic release angles
+/- (625+120*j) mdeg, j=0..23, distinct from training and primary hold-out
angles, same 60 s manifest and no retuning. Report all trajectories,
count of angular passes and faults/terminations, peak absolute displacement
and velocity, final displacement and velocity, and drift distributions
(min, median, 95th percentile, max) over completed trials; terminated
prefixes and durations are separate, not silently excluded or filled in.
No physical motion-envelope approval follows from C2; hardware safety
limits are not relaxed. Offset/bias stress scenarios are
not promised robust; identify angle, drift, gyro-only, motor or contact
outcomes separately.

Proposal for maintainer approval: retain qualified zero-pitch fixed-gain
API for SIM-00 nominal characterization only. Before ANY powered physical balance
or release trial require a separately designed and
differentially qualified bounded pitch-reference/equilibrium trim through
balance-control. Trim requires causal calibrated evidence or an explicit
configuration, not truth; raw physical pitch/upright/lateral/age gates
remain unchanged, PID error becomes measured pitch minus reference only
after those gates, external derivative unchanged for constant trim.
Define reset/rearm behavior, range, slew and overflow before implementation;
do not infer a trim from a hidden physical parameter. Require independent
qualification of trim under measured CG offsets, sensor residual bias,
physical torque/geometry and a safe bounded motion envelope before physical
balance trials; neither calibration alone nor a simulated C2 pass is
sufficient. A true velocity outer loop is deferred until an observable
velocity source with quantified error is established (e.g. wheel encoder
or separately validated observer); do not prescribe hardware in SIM-00.
Even compensated pitch can drift: physical station keeping needs its own
qualified means of observing and constraining motion. Record physical
transfer BLOCKED until those prerequisites and runtime safety are satisfied.

The existing EstimatedBalanceController owns a private PID and exposes
no gain-change method. Fixed gains via new_with_pid are sufficient for
SIM-07; dynamic adaptation is NOT currently supported by the qualified
wrapper. Before any dynamic-gain experiment or neural supervisor, propose
a separate qualified API on balance-control using pid-core PreserveIntegral
only, atomic per accepted new sample (not a second PID step), preserve
first-zero/reset, fault, saturation, freshness, geometry, deadline and
watchdog gates; invalid proposals have an explicit transactional rejection,
no state mutation or renewal. Limit gain range/rate by qualified policy;
no bypass/inner mutable escape, no automatic Bumpless mode. Qualification
must cover legacy behavior bit-for-bit, transitions, fault races and
embedded timing. Until approved and separately qualified, this interface
is a documented dependency, not an implemented capability or SIM-00
software modification. No network or neural inference in SIM-00.

### Frozen synthetic closed-loop manifest (proposed before R1 implementation)

C2 uses F1 geometry with ideal actuator and F6 dynamic, each on level
ground, a=0, initial position zero and zero v/omega, signed release angles.
Nf=200,u=16, motor_sign=-1 for synthetic forward-positive mapping,
max_steps_s=15000, PID integral bounds +/-15000 steps/s before polarity;
max_abs_angle_mdeg=30000, lateral abs(up_y)<=sin(10 deg) Q30 rounded
to nearest integer, allowable sample interval 1000..5000 us and
max_sample_age_us=7000 (hard estimator timing domain 500..10000 us).
Use production default estimator settings and explicitly serialize the
complete configuration and version, identity calibration/mount, no
acceleration aid, gyro-only continuation forbidden for primary C2.
IMU 416Hz, ±4g and ±500 dps, quantization from ST datasheet (0.122 mg/LSB,
17.5 mdps/LSB), zero residual bias/noise for nominal, nominal acquisition
delay 0, computation 109 us, transport 0; the section 6 synthetic causal
first-order filters are enabled nominally (gyro 135.9 Hz, accel 200 Hz,
steady initialization from the held observation), without claiming exact
LSM6DS33 filtering. Filter-off is an explicit R1 sensitivity case; latency
cases also in R1. Slew and torque feasibility as in F6. Synthetic fixture
held at chosen release angle through initialization until actual estimator
Valid/reference-ready; no fake time credit. Arm at completion of an accepted
disarmed sample, while held; process first valid armed update (zero demand),
release immediately at that zero command's application; t=0 is release.
No override of estimator or first-zero. Record initialization/arming
timestamps; fail if not ready within 5 s. No post-release immobilization.
Search and freeze one independent rational gain set per actuator fixture
(ideal F1 and F6 dynamic); these need not be the same gains. Select only
with search angles ±2 deg and training seeds; held-out ±1.5 and ±2.5 deg,
both signs, independently reserved. Do not select candidate using held-out
or motion-characterization results; freeze gains and manifest first.
Primary GyroOnly=false; conditional separate characterization true only
with explicit production qualified bounds from the synthetic sensor
configuration, check episode expiry/recovery and report separately. Never
use a permissive policy to rescue primary C2. A single rejected acceleration
reference in the primary armed policy can latch GyroOnlyNotAllowed; this
is a genuine supervision constraint, not a simulator defect.

## 10. Prospective quantitative acceptance and reference fixtures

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
F3: F1 scaled by k=2,3,1.7, all force/torque/inertia/mass/loss scales.
CE1 and CE2 as in section 8; apply known equal torque and compare only
common valid contact-free trajectory prefixes.
F4: independent locked axle pivot and nonlinear unforced mobile trajectory
from independent equations/solver, same geometry but oracle must not link
production mechanics. Locked axle means x fixed by external fixture, all
motor/passive losses off, phi=-theta+constant; do not confuse electrical hold.
For contact M5 use F5a=F1 with mu=0.05, initial theta=+/-0.05 rad, v=omega=0,
normal guard 60 deg; F5b=F1 with mu=1, guard explicitly off, body envelope
unchanged, same initial state. If another constraint terminates earlier,
exercise the geometry root independently by prescribed kinematic sweep
from 0 to 110 deg at 1 rad/s (not physical free fall); separately exercise
N<=0 via independently prescribed state/loads. Guard-only F1 is a third
termination fixture. Exact touching/invalid initial tests independently
construct the corresponding geometry/contact state. Reference compare
horizons stop before contact.
F6 dynamic-control fixture: F1 geometry, passive losses zero, enabled
c_em_i=0.05 N m s/rad per wheel (total 0.1), same synthetic rotor and
command curves 0.3 at 0, 0.15 at 10 and 0 at 30 rad/s. F7 sensitivity:
F6 with total c_em=0,0.005,0.02,0.05,0.2 separately; zero is a negative
control, not nominal. F6 magnitude is retained from the R1 synthetic fixture; R2 corrects the
relative-field damping law, not measured motor data. All fixtures with
fixed F1 geometry use r=0.05 m. C2 command slew limit
20 rad/s² relative mechanical per wheel (equivalent 20*Nf*u/(2*pi)
steps/s²), rate <=15000 input steps/s; 50 rad/s² remains a separate R1
stress case. Lower nominal slew is motivated by acceleration-reference
sensitivity in independent R1 review and requires requalification, not
measured hardware capability. Apply slew causally from zero at
release, not instantaneous target jump; record clipping. Ideal speed
constraint only for feasible torque and contact; no phase slip permitted
in dynamic qualification. Corrected F6 feasibility remains to demonstrate.
Threshold notation absolute |error| unless stated; use SI and normalized
scales 1 m, 1 rad, 1 m/s, 1 rad/s, 1 J, 1 N or 1 N m where relevant.

| ID | Frozen proposed test/acceptance |
| --- | --- |
| M1 | F1 equilibrium xdd and thetadd <=1e-12 SI; translation v=0.1, omega=theta=0 remains exact within 1e-10 over 1 s. F2 tilted equilibrium p=0, v=omega=0 with no input -> same acceleration limit. |
| M2 | 10,000 seeded admissible (theta,v,omega,tau) cases across theta +/-0.9 rad, v +/-0.5 m/s, omega +/-4 rad/s, tau +/-0.6 N m; symmetric mass and independent Newton–Euler residual <=1e-10 times max(1, RHS scale) per equation; reject invalid configurations and nonfinite states. RHS tests do not imply feasible contact. |
| M3 | F1 unforced theta=+/-1e-5 rad, omega=0, v=0; compare small-angle analytic solution over 0.1 s, relative theta error <=1e-5 and increasing abs(theta). F4 nonlinear trajectories positive/negative 0.05 and 0.5 rad through first event; mirror symmetric within 1e-8 SI. |
| M4 | F1 smooth unforced 0.2 s, theta=0.05, v=0.1, omega=0.1: absolute energy drift <=1e-8 J, generalized x momentum drift <=1e-8 kg m/s. F2 with no input, analogous interval, energy nonincrease within 1e-10 J/accepted step; power integral residual <=1e-7 J. |
| M5 | F5a adhesion, F5b body/guard and explicit fixtures above, including contact lost N<=0, initially invalid/exactly boundary and crossing tests. Event time within 1 us of independent reference and residual within 1e-5 m for geometry or 1e-4 N for force threshold. No post-event data, no false successful balance. If free fall cannot reach a root, use the separately specified kinematic/force fixture, never count a missing event as PASS. |
| A1 | Pulse count matches independent rational accumulator at each event (zero integer error); phase travel per external pulse 2*pi/(Nf*u), continuous commanded angle error <=1e-10 rad for up to 100,000 pulses; DIR reversal, hold, enable and resolution tested. |
| A2 | Reaction-pair power residual <=1e-10 N m or W; abs(tau_i)<=T+1e-12 N m; disabled electromagnetic torque exactly zero, passive effects separately tested. Synchronized co-rotation at 0,5,10,20 rad/s must give zero damping and zero torque at zero phase error; stationary hold damps either direction. Separate continuous-phase unloaded rotor oracle (Jw/2, synchronized from rest, zero passive losses, 1 rad/s² field ramp to 20 rad/s, hold rate 1 s; discrete pulse behavior separately in A1) must have no cycle slip or persistent loss and final speed error <=0.1 rad/s; no absolute-speed artificial drag. Detent-only oracle counts Nf stable minima over [0,2*pi), verifies torque = -dU/dphi (independent analytic derivative or converged finite difference <=1e-8 N m), period 2*pi/Nf. Test each envelope knot, rotor stopped while high command rate, plus/minus pi/2 warning, 10 ms persistence, plus/minus pi well crossing (including exact boundary and reverse), hold, jam and reset; exact classifications with thresholds in section 4. No fake ideal following when torque infeasible, no automatic resync. |
| N1 | Smooth F1 theta=0.05,v=0.1,omega=0.1 and F2 same state, unforced 0.2 s; F6 initially theta=0.01,v=omega=0, hold phase synchronized, duration 0.1 s. Compare h=100/50/25/12.5 us, coarse 2/1/0.5 ms on smooth intervals, observed order>=3.5 before roundoff on smooth cases only; all cases and nonsmooth envelope/phase crossings max component discrepancy <=1e-6 SI against independent converged reference uncertainty<=1e-8, compare event time <=1 us. Include stiffness and high pulse rate stress, refuse unsupported h or reduce explicitly. |
| N2 | 60 s exact upright uniform translation is a smoke test only (nonzero pitch perturbation must diverge as M3); independent conservative hanging fixed-pivot pendulum around downward equilibrium, initial displacement 0.2 rad from downward, zero rate, 60 s, finite and energy drift <=1e-6 J. This separate oracle has no upright guard/contact model. Unstable falls end on events. |
| S1 | Ideal analytical static pitch, pure axle acceleration, pure angular acceleration, pure centripetal and combined offset/rotation cases: f and gyro error <=1e-9 SI before quantization; transform all 24 proper mounting permutations. |
| S2 | Half-LSB quantizer bound before clipping, documented ties away from zero, independently calculated integer conversion within one physical-unit LSB of raw-scale result; exact validity and saturation flags. Replay noise seed exact; synthetic zero-mean noise 100,000 draws mean within 5 sigma/sqrt(N), variance within 3% of configured variance for normal model; zero noise exactly zero. |
| T1 | Existing exact timestamp/precedence tests 10,000 periods at 416,208,833 Hz within declared estimator timing, jitter, drops, invalid data, latency and independent watchdog. Include 109 us, deadline inclusive and +1 us; watchdog expiry between entry and completion, no ClockRegression on valid serial calls, immediate external inhibit and suppression even if wrapper succeeds; explicitly test 208 Hz margin, rejected intervals and late commands. |
| C1 | Historical debug/release tests, fmt, strict clippy/rustdoc, RISC-V and ESP32-S3 checks pass; host workspace includes sim, embedded CI explicit three-package selection with prior flags. No production source changes or truth access. Lifecycle and stage clock monotonic exactly; tests preserve historical gates rather than literal workspace selector. |
| C2 | Both ideal F1 and corrected F6 dynamic with frozen section 9 manifest, independent fixed positive Ki PID gains per fixture, modal criterion section 9 required, PD negative control rejected. Held-out +/-1.5 and +/-2.5 deg, 60 s from release; peak abs(theta)<=10 deg, from 2 s abs(theta)<=1 deg and RMS<=0.5 deg; no fall, contact, fault, deadline or dynamic cycle slip/persistent loss. Require separate motion characterization (48 diagnostic angles in section 9); no displacement or velocity threshold for angular PASS. This is not a full-state or physical-safety qualification. No feasible gain -> FAIL, not reduction of horizon. |
| C3 | Report command saturation, slew-limit and torque-limit fractions separately, effort integral (steps/s)^2 s, peak displacement, final velocity and settling forever within 1 deg to horizon; nominal acceptance command saturation<=10%, no deadline faults. Compare PD negative control and PID under identical manifest; PD never qualifies for ideal speed-input stability. |
| R1 | Keep prior m,I,l,mw,Jw individually +/-20%, torque -20%, delay 109/200 us and 0/1 dropped sample; add a=+/-0.0005,+/-0.002 m, residual accel X bias +/-1,2,10 mg, synthetic filter on/off, slew stress 50 rad/s², total sensor-to-command nominal 1 ms (acquisition 0.35 ms, compute 109 us, transport 541 us; no actual I2C measurement), F7 damping and detent/friction sensitivity. Frozen nominal gains per fixture, all cases classified over 60 s or first event; robust required subset m,I,l individually +/-10% stays C2 angular and modal criteria; separate mandatory motion metrics, other cases exploratory stress classification, no promise of success. Offset/bias failures constrain transfer; no silently recentered physical tilt or retuning. Robust trim required and separately qualified before physical balance trials. |
| R2 | Matched nominal unperturbed and +/-1 N axle-force pulse for 0.1 s at t=4 s in each nominal fixture and each primary held-out release angle, horizon 60 s. Establish nontrivial injection independently: unforced-vs-forced F1 equilibrium mechanics oracle with no control over 0.1 s must show peak pitch difference >=0.1 deg, and measured simulated impulse must be +/-0.1 N s within 1e-6 N s (verify suppressed-pulse mutant rejected). Report the actual closed-loop peak deviation; a smaller response is not a failure if injection is verified. Within 2 s after pulse end, pitch deviation from matched trace <=0.2 deg, remains <=0.2 deg for at least 2 s; C2 peak/fault/contact/slip and angular settling retained (allow the specified 2 s recovery window after pulse, then apply steady-state limits to end). Log motion and terminal drift separately, no position/speed gate or retuning. +/-5 N pulse remains explicit stress case; classify outcomes and correctly inhibit if production faults, no mandatory survival. Missing trains correctly classify and inhibit. |
| I1 | F1 vs F3 k=2,3,1.7 and CE1/CE2 known equal torque, common valid prefix 0.2 s, identical IMU <=1e-8 SI. Require explicit scale and lumped-parameter ambiguity, not unique masses. Scaled sensitivity relative singular threshold 1e-6 algebraic diagnostic only; assess practical rank using noise-whitened sensitivities, profiles and uncertainty, insufficient excitation and noise; never equate numerical rank with identifiability. |
| I2 | F4 fixed axle gravity-only, falls +/-0.05 and +/-0.15 rad, zero rate, 0.2 s pre-impact, independent solver. Noiseless beta=mgl/C relative error<=1%; noisy synthetic sigma_gyro=0.002 rad/s,sigma_acc=0.02 m/s², 20 distinct seeds, at least 18/20 estimates within 1% relative error (rejections count as non-success, report all); no fabricated individual parameters. Compare detent/friction mismatch and reject unsupported model or report predictive limits explicitly. |
| I3 | Held-out F4 falls +/-0.1 and +/-0.2 rad, zero rate, 0.2 s; independent data, same known sensor geometry, nominal beta deliberately +20% wrong. At every amplitude/sign in noiseless data identified angular, gyro and accel RMSE each <=50% of corresponding wrong-nominal RMSE AND <=0.01 rad,0.05 rad/s,0.2 m/s² respectively; zero reference RMSE requires <=1e-8 SI independently converged tolerance. Lock reference thresholds from named wrong model, challenge mutation using that same wrong model (must fail each trajectory). Report noisy/mismatch outcomes against noise floor, reject unobservable or unsupported cases. Mobile active identification requires pre-registered additional observable parameter/trajectory contracts reviewed before results. |
| D1 | Same executable/config/seed CSV and summary byte-identical; independent oracles, role-separated seeds; 100% of pre-registered non-equivalent mandated mutants killed (sign, reaction, inertia, acceleration, time, saturation, torque limit, truth, ambiguity); equivalent mutants require independent rationale, no excluded surviving non-equivalent mutant. |

C2/R1/R2 are revised prospective synthetic targets, not claims of achieved
balance. Review results on aafc221 motivated the revision, not acceptance
of an already observed candidate. R2 corrects the physical scope of C2
and R2: neutral motion is characterized separately (no fabricated station
keeping verdict), duration/modal/angular gates retained, and pulse and
actuator fixtures revised before implementation. Revalidate feasibility
with corrected motor and enabled filter; no previous exploratory run
constitutes qualification of this contract. If infeasible, report failure and investigate without
retrospective threshold changes or permissive policy substitution. Tests using ideal feedback truth
can be mechanics diagnostics only, not C2. I2/I3 deliberately restrict first
identification target to an observable ratio; mobile identification needs
its own sensitivity and validation contract before experiments. A synthetic
contact limit may reject some trajectories; compare only common valid
prefix for numeric tests and explicitly compare termination separately.
No qualifying real-robot thresholds can be fixed without measured geometry,
motor envelope, sensor calibration and safety envelope; label these BLOCKED
for physical transfer, not software acceptance waived.

## 11. Stage gates and independent review

SIM-02 implements mechanics and algebraic fixtures M1–M2 only (M1 uniform
translation verified algebraically; numerical 1 s replay belongs to SIM-04), with
explicit M3–M5 deferred (not waived or marked PASS). SIM-03 actuators
A1–A2 algebraic/discrete tests; any integration-dependent cases remain
pending until SIM-04. SIM-04 implements integration N1–N2, M1 numerical replay, M3–M5 and
remaining A1–A2 dynamic/event cases and T1 scheduler components. The
full mechanical and actuator dynamic contract closes only after SIM-04.
SIM-05 S1–S2,
SIM-06 T1/C1 production adapter, SIM-07 C2–C3 gain search, SIM-08 R1–R2
robustness, SIM-09 I1–I3 identification and prediction, SIM-10 independent
qualification Q01–Q14 including D1, historical tests and host/embedded CI.
No work beyond current gate without approval. Each stage has its own commit,
test evidence and remaining limitations. Gain adaptation is an explicitly deferred, separately qualified wrapper
API dependency (section 9); current fixed gains through existing APIs,
no neural model.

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

## 12. R1 review traceability (historical)

Independent report at aafc221: B1–B3, Maj-1–10, O1–O7. Sections 3 and 6
retain the validated mechanical and IMU equations. B1: section 9 modal
criterion/PID, C2–C3/R1–R2. B2: section 4 explicit damping, F6/F7 and
frozen slew. B3: section 11 stage gates, F5a/F5b and M5. Maj-1/2:
passive detent/friction and phase/command-rate thresholds in section 4.
Maj-3: events and N1; Maj-4: serial wrapper/independent gate, T1;
Maj-5: explicit embedded CI package selectors; Maj-6/7: section 9 proposes
separate qualified trim/gain interfaces, no invented measured velocity;
Maj-8: CE1/CE2 and I1; Maj-9: I2/I3; Maj-10: frozen manifest and policy.
O1 filter stand-ins; O2 scale factors; O3 hanging pivot oracle; O4 R2
nontrivial excitation; O5 1 ms delay; O6 practical identifiability; O7
Pololu references. All synthetic thresholds and architecture choices are
proposals pending maintainer acceptance. Physical unknowns (motor damping,
torque curves, detent, masses, CG, contact, sensor configuration and actual
end-to-end delays) remain open; yaw/roll outside model. No reality claim.
Review differential first; rerun independent linear stability, damping,
contact fixtures, numerical, API and identification checks. A failed
feasibility target remains FAIL/BLOCKED as appropriate; no stage advances
without independent review and maintainer approval.


## 13. R2 differential review traceability

Independent report SIM-01-R1 at 02f78fe: PASS with reserves, B1–B3 lifted;
SIM-02 M1/M2 equations confirmed unchanged. R2 resolves the outstanding
contract issues before implementation rather than deferring corrections:

- Maj-R1-1: section 4 and A2, damping relative to the moving field,
  explicit causal executed rate, synchronized co-rotation and ramp oracle.
- Maj-R1-2: section 4 and A2, Nf detent minima and consistent potential.
- Maj-R1-3: R2 1 N pulse, independently discriminating injection,
  angular recovery and separate drift; 5 N stress classification retained.
- Maj-R1-4: C2 angular/modal gate, R1 consistent, 48-angle mandatory motion
  characterization independent of gain selection. No hardware motion claim.
- O-R1-1: ideal observation and low-frequency reference assumptions noted.
- O-R1-2: 20 rad/s² nominal slew, causal nominal filters, stress variants.
- O-R1-3: separate frozen gains for ideal and dynamic fixtures.

The independent reviewer corrected a false velocity-feedback artifact in
its own R1 exploratory simulator; updated sweep counts do not constitute
qualification of the new R2 model. Recheck s_moteur, n_modal, p_r2,
o_conjoint, r_drift or equivalent independent oracles against the R2
manifest. Confirm actuator, modal and physical-transfer contracts; report
FAIL/BLOCKED if feasibility cannot be established. Sections 2–3, the IMU
physical equations and SIM-02 M1/M2 gates are unchanged. Mechanical
model implementation remains subject to maintainer approval. No code,
firmware, bench activity or hardware authorization is part of R2.
