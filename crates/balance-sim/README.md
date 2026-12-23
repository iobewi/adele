# balance-sim

Host-only, dependency-free Rust library for the Adele planar two-wheel
inverted pendulum. SIM-02 implements the pointwise nonlinear mechanical
model and SIM-03 the pointwise stepper model; see [SIM-01-R2 design](../../docs/simulation-design.md), sections 2–3.

## Mechanical API

- `Parameters`: body mass and COM inertia, combined wheel mass and inertia,
  COM offsets, radius and track width, gravity, damping, rolling resistance,
  adhesion, body-envelope vertices, guard and IMU mounting metadata.
  Scalars carry explicit provenance; assumed intervals must contain their
  selected value. Sensor mounting is validated and used by the SIM-05 IMU.
- `Mechanics::new`: validates configuration and worst-case normalized
  mass-matrix determinant. The validated model cannot be mutated in place.
- `State`: axle position and velocity, unwrapped pitch and pitch rate.
- `Loads`: total wheel torque, external axle force and body moment.
- `Mechanics::evaluate`: pointwise acceleration, derived wheel and rotor
  kinematics, energy, power, generalized momentum, contact demands and
  geometric clearance. The scaled 2x2 solve checks the normalized determinant,
  finite results and per-equation residual. Numerical and configuration
  failures return typed errors.
- `Mechanics::validate_initial`: additionally rejects unsupported planar
  contact or an initially reached guard.

All quantities are SI. Positive pitch is nose down, and positive motor
torque acts forward on the wheels and negatively on the body. Wheel
rotation is derived from axle position, and relative rotor rotation
subtracts body pitch. Wheel/rotor mass and inertia are **combined** totals
for the two wheels. Body inertia is specified about its COM, with the
parallel-axis term added exactly once.

`evaluate` deliberately returns valid algebraic results even when a
no-slip/contact assumption is violated, for residual testing. The caller
must inspect `ContactStatus::is_supported` before using them as physical
trajectory data. Neither slip, lift nor collisions are simulated. Guard
equality, body contact and nonpositive normal force are terminal validity
flags; friction equality is admissible. A future integrator must detect
the first crossing and stop, not continue invalid dynamics.

There are no real robot parameter values in this crate. Synthetic F1 and F2
are defined in the tests with explicit provenance; they exercise the
quantitatively frozen M1/M2 criteria. The box extent along Y is synthetic
metadata (the planar equations use only X and Z).

## Tests and scope

```sh
cargo test -p balance-sim
cargo test -p balance-sim --test mechanics -- --nocapture
cargo test -p balance-sim --release
```

M1 checks stationary equilibrium, exact uniform-translation algebraic
solution, and displaced-COM equilibrium. The numerical 1 s replay remains
in SIM-04. M2 checks 10,000 seeded states on each of F1/F2 against independent
body/wheel Newton–Euler balances and direct physical kinetic energy, plus
invalid inputs. Additional pointwise tests exercise reaction sign, unstable
upright response and contact classification; they do not close M3–M5 or
qualify event localization. The initial SIM-04 temporal components are described in
[SIM-04 progress](../../docs/simulation-sim04.md). No sensor noise,
controller adapter, gain search or physical qualification is implemented here.

Host CI includes this crate. Target builds explicitly select the existing
three embedded crates, including the former RISC-V checks/builds and Xtensa
builds. No dependency or change to their production sources is introduced.

No motor operation is authorized.

### Configuration bounds (SIM-02 O-2)

Physical sign constraints apply to both the selected quantity and every
value in its assumed interval. The pitch guard interval also stays within
(0, pi]. An envelope must supply at least one finite vertex with representable
radial extent. A point or line is permitted as an explicit contact probe, not
a physical body reconstruction; the frozen contract does not impose a
minimum hull dimension. A body below ground at a particular pose is an
invalid initial state, not necessarily invalid body-fixed geometry.
Subnormal scales can lose significant relative accuracy; construction is
not an accuracy guarantee at arbitrary physical scales. Use normal,
well-scaled SI configurations for trajectory work.

### Error and contact semantics (SIM-02 O-3)

When required normal force is nonpositive, adhesion is not evaluated:
`exceeds_adhesion == false` in that case does not imply sufficient
adhesion. Loss of normal contact independently makes the state unsupported.
The error type implements the standard Rust error and display traits.

## Instantaneous actuators (SIM-03)

`motor::Motor` takes validated two-phase step resolution, configuration-
specific rotor and command torque curves, relative-field damping and
optional passive detent/Coulomb terms. All scalar physical inputs have
explicit provenance; no fixture values are measurements of Adele.
The selected out-of-domain policy is zero electromagnetic torque with
separate flags for each curve. Disabled commands have zero authorized rate;
hold keeps the phase and uses rate zero. `PulsePhase` represents explicitly
executed, forward-normalized external STEP events: no clock, rate limiter,
polarity adapter or fractional pulse scheduler is implemented here.
The caller supplies the authorized executed envelope rate; changing it
does not change phase. The command angle is relative mechanical angle,
not electrical phase, and electrical phase error uses Nf/4 cycles per turn.
Only explicit synchronized initialization sets the origin. Integer count
and phase resolution overflow return an error rather than losing events.

`Motor::evaluate` returns instantaneous electrical phase error, well index,
warning, available and electromagnetic torque, passive torque, detent
energy and friction power. A warning/well index describes the instantaneous
state, not a proven dynamic slip, persistence, stall or reset. Those
event classifications, the timed A1 accumulator and unloaded-rotor
ramp oracle are pending SIM-04. The input curve configuration must match
the operating point; no physical current/voltage scaling is assumed.

`evaluate_pair` derives rotor angle x/r-theta and rate v/r-omega, sums the
two transmitted torques and invokes the qualified mechanics once. Unequal
wheel torque requires an explicit external ideal yaw constraint.
Its combined energy adds the detent potential once; its power excludes
conservative detent work. Electromagnetic damping is not passive axle
damping. Use the mechanical contact validity flags before interpreting
any sample as a physical state.

### Numerical conditioning (SIM-02 O-1)

The constructor tests the all-angle worst-case normalized determinant
1-rho² against the unchanged 1e-8 threshold. This bounds the scaled
condition number (1+abs(rho))/(1-abs(rho)) by approximately 4e8, not the
unscaled condition number or forward error. Evaluation independently tests
the determinant, finite intermediate/results and the per-equation residual
1e-10*max(1,abs(RHS)). Independent SIM-02 review observed frequent residual
rejections from 1e-8 to 1e-6 (52–62%), 3% around 1e-5, and none around
1e-4 or higher in its 4,000-case-per-band campaign. Near the threshold,
rounding can obscure residuals (reported exact residual up to 3.2e-9,
accepted solution relative error below 3e-8 in that campaign).
A future integrator must propagate evaluation errors and terminate,
not silently loosen the threshold or accept an invalid RK stage.
These observations are empirical, not a new domain restriction.
Construction admissibility is distinct from successful evaluation.

## SIM-04 initial temporal API

`integrator::advance` evaluates the qualified plant at all RK4 stages,
advances one constant-input segment and returns the last supported sample,
work integral and contact/event bracket. `clock` provides exact rational
period deadlines, a signed integer phase accumulator and a loss latch.
`drive::Drive` composes these for common-mode authorized constant rates.
The command must already be authorized and slew-limited by the caller.
This is SIM-04 work in progress; see the linked status for unqualified
dynamic, constraint, scheduler and event-localization cases.

## Virtual IMU (SIM-05)

The host-only `sensor` module separates ideal SI kinematics, configurable
analog bias, scale, noise/drift and causal filter state from raw six-axis
observations. The observation includes acquisition time, signed codes,
physical-unit integer options and saturation flags. Advance the sensor
through physical-time knots before acquiring; reading does not advance it.
See [SIM-05](../../docs/simulation-sim05.md) for the numerical and
reproducibility contract. Production estimator integration is SIM-06.

SIM-06 introduces the production observation adapter and independent noise
calendar; see [SIM-06](../../docs/simulation-sim06.md).
