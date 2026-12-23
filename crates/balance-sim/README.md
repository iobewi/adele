# balance-sim

Host-only, dependency-free Rust library for the Adele planar two-wheel
inverted pendulum. SIM-02 implements the pointwise nonlinear mechanical
model; see [SIM-01-R2 design](../../docs/simulation-design.md), sections 2–3.

## Mechanical API

- `Parameters`: body mass and COM inertia, combined wheel mass and inertia,
  COM offsets, radius and track width, gravity, damping, rolling resistance,
  adhesion, body-envelope vertices, guard and IMU mounting metadata.
  Scalars carry explicit provenance; assumed intervals must contain their
  selected value. Sensor mounting is validated but no IMU samples are produced.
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
qualify event localization. No motor, numerical integrator, sensor noise,
controller adapter, gain search or physical qualification is implemented
here.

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
