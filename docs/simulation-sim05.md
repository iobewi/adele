# SIM-05 — Virtual IMU

Implements the frozen SIM-01-R2 section 6 and criteria S1/S2, without
modifying the qualified embedded crates, plant equations or scheduler.
SIM-06 will connect observations to the production estimator and controller.

## Units and interface

- `sensor::forward(&mechanics, kinematics)` evaluates the rigid-body point
  kinematics in the physical sensor frame. `Kinematics::from_supported`
  accepts a supported plant evaluation; explicit synthetic kinematic
  fixtures can supply the fields directly. No artificial roll or yaw.
- `Ideal` and `Sensor::analog_si()` are diagnostic SI values, not controller
  inputs. Physical mounting is the validated mechanics configuration, not
  the calibration setting. No true acceleration hint is supplied.
- `Sensor::new` initializes at a physical timestamp with the held analog
  value; `advance_to` moves the sensor along physical-time knots, not IMU
  reads. The caller must provide appropriate knots, split at discontinuities,
  and refine the knot spacing for convergence of the forcing approximation.
  Use `replace_at_current_time` for a discontinuity at the current instant;
  it preserves enabled filter state, drift and noise.
- `acquire` returns the acquisition timestamp and six readings of the raw
  signed code, optional converted API integer, and independent saturation
  flag. It advances neither time nor RNG and is repeatable at that instant.
  Acquisition schedule, delivery, missing samples and adapter are SIM-06.
  The sensor itself does not impose an ODR.

## Analog and stochastic model

Row-major sensor-frame mixing, independent positive scale, bias, linear
drift, optional Brownian drift and independent normal white noise precede
the optional filter. All analog coefficients carry Quantity provenance.
Noise is drawn at the explicitly supplied analog knots, not at every read;
Brownian increments scale with the square root of the knot interval.
Changing the knot schedule changes the stochastic realization and filtered
noise variance. Fix that schedule when comparing seeded traces; it is not
a measured IMU noise spectral density.

SplitMix64 with gamma 0x9e3779b97f4a7c15 and the standard finalizer uses
stream initial state mix(seed + gamma * (index+1)) modulo 2^64 in the
qualified SIM-05 revision. SIM-06 mixes the seed first (see simulation-sim06.md).
Stream indices
0..5 denote accel X/Y/Z and gyro X/Y/Z white noise; 6..11 denote their
independent Brownian drift. Each normal draw uses two 52-bit open-interval
uniform bin midpoints and Box-Muller cosine; no cached values. Sigma zero
returns exactly zero and consumes no draws. Seed, parameters, knot schedule
and build/target must match for bitwise replay. Cross-target libm
differences are not promised bit-identical.

The optional causal first-order filter is integrated over each knot
interval with either the previous analog value held or linearly interpolated
forcing. The analytic first-order solution uses cancellation-resistant
coefficients. The nominal synthetic stand-ins use 200 Hz accel and 135.9 Hz
gyro cutoff, zero drift and bias/noise. No claim is made about measured
hardware transfer or noise.

## Quantization and flags

Nominal sensitivities from the frozen design: 122 ug/code and 35/2 mdeg/s/code,
signed codes [-32768,32767]; configurable rational sensitivity and bounds
with explicit datasheet/synthetic provenance. SI conversion uses g0=9.80665
m/s², independent of plant gravity, and 180000/pi mdeg/s per rad/s.
Round the computed raw quotient nearest, ties away from zero, then clip to
raw bounds; saturation means a rounded code was clipped. Convert the
clipped raw code with exact integer rational arithmetic, ties away from
zero. Reject a converted rational magnitude beyond +/-16,000,000 ug or
+/-2,000,000 mdeg/s with None, rather than wrapping. Raw saturation and
physical range validity are independent; valid() requires both a representable
integer and no raw clipping. Nonfinite computations and invalid config are
typed errors. Failed advances leave time, filter and PRNG state unchanged.

## Tests

`cargo test -p balance-sim --test sensor -- --nocapture` covers the static,
translation, angular and centripetal cases; a separate world-vector oracle
checks 24 proper mountings with mixed kinematics. Exhaustive signed-code
quantizer checks cover both nominal sensitivities, ties and flags.
100000 draws per axis test configured mean and variance, stream independence,
zero noise, drift and deterministic replay. Exact step and ramp filter
solutions test physical-time advancement and acquisition independence.
`scripts/sim05-mutations.py` tests behavioral mutations in a disposable copy.

SIM-04 m-11 remains open and does not change during SIM-05. No hardware,
physical parameters or production estimator behavior are qualified by SIM-05.
No SIM-06 work before maintainer authorization.
