# SIM-03 — Instantaneous actuator implementation and qualification mandate

Base: SIM-02 candidate 324461db922037e1d523811a99a126fa722637a9,
tree 8241b1af2461f438d9566d0d0fa0d92f58cc5106; frozen design
SIM-01-R2 012862d1791bca7f1c52c6adb2e8420ab4de0d39.
PR #8 remains Draft. The candidate must be identified by its exact
remote SHA and tree before independent qualification.

## Scope and evidence

A1 discrete position accounting: explicit authorized STEP events, direction,
hold, disable, resolution and phase travel up to 100,000 pulses. A1 timed
rational accumulator, pulse timing, slew and polarity adapter remain SIM-04
or the later adapter gate, not certified here.
A2 pointwise: per-wheel phase and rate, independently supplied envelopes,
zero outside domain, field-relative damping, saturation, disabled
electromagnetic torque, detent energy and passive friction, half-open
phase well and warning, pair coupling. Time-dependent loss latching,
crossing counts, persistence, jam constraint and unloaded rotor ramp
are pending SIM-04. No integration or embedded/hardware activity.
Synthetic fixtures, not measured motor data.

Permanent tests include a 15,129-case independent affine capacity oracle,
300,000 signed pulse events across three resolutions, 200 detent minima
and finite differences, sign and mechanical reaction tests. The temporary
mutation campaign is reproducible with `python3 scripts/sim03-mutations.py`;
a compiler failure does not count as a behavioral detection. Results
must be collected from the exact candidate CI, not inferred from test code.

## SIM-02 observations

- O-1: README documents determinant, residual, empirical risk band, and
  future solver rejection. The contractual threshold is unchanged.
- O-2: physical domain checked over the full assumed interval, radial
  envelope representability checked. Point probes and initial penetration
  documented rather than changing the frozen geometry domain. Subnormal
  accuracy is not guaranteed. Differential mechanical tests remain required.
- O-3: lost normal contact means adhesion unevaluated, and the error
  implements Display and Error. Existing flag semantics are unchanged.
- O-4: open through SIM-04. Preserve the independent SIM-02 review's
  baseline of 18 non-equivalent surviving mutants and two equivalent ones.
  Non-equivalent: five power mutants; potential and total energy;
  generalized momentum; one-direction adhesion; four exact contact
  equalities; one-direction pitch guard; sign of sine in body clearance;
  rotor angle; solve residual; nonfinite output guard. Equivalent:
  evaluate-only determinant guard (constructor worst-case guard), and
  solve-only finite guard (residual/output guards catch same cases).
  These are the review's categories, not reconstructed patch identities.
  Obtain the exact patches from SIM-02 independent evidence before
  declaring the mutation baseline fully reproduced. No waivers.

## Independent qualification mandate — Claude

Do not change the candidate or use hardware. Confirm PR Draft, exact
commit/tree and unchanged SIM-01-R2 design, embedded crate trees and
all historical test names. Derive oracles independently of implementation.
Report PASS/FAIL/BLOCKED per control; report integration-dependent portions
as deferred, not passed.

1. Identity and diff: separate O-2/O-3 commits; no solver, IMU, controller
   or embedded changes.
2. Configurations: sign and physical provenance bounds, sorted finite
   curves, zero/negative and extreme values, point probes, asymmetric
   geometry, invalid initial states, numerical conditioning.
3. Discrete A1: independently accumulate integer counts and rational angle
   increments, both directions, reversal/disable/hold, multiple resolutions;
   no reset or phantom pulse. Scheduler timing is not in this candidate.
4. A2: separate rotor/command envelopes including distinct knots and both
   signs, endpoints and adjacent values, stalled rotor with high authorized
   rate, zero-outside policy, damping relative to field, saturation, hold,
   disabled and zero command; check SI units and errors against independent
   higher precision equations. Thresholds per frozen section 10.
5. Phase classes: exact ±pi/2, ±pi, neighboring representable values,
   reverse sampling and multiple wells, no claim of dynamic loss.
6. Passive detent/friction: count 200 stable minima, period and derivative
   within 1e-8 Nm, disabled behavior and nonpositive friction power.
7. Coupling: independent Newton–Euler and virtual work including opposite
   reaction, combined inertia exactly once, relative speed/angle, power
   residual <=1e-10 W, no duplicated damping, unequal pair rejection
   unless declared external yaw constraint.
8. O-1 and O-3: empirical near-singularity band, typed errors, contact flag
   meaning; numerical failures propagate with no silent state modification.
9. M1 and M2 differential non-regression: replay previous qualified
   fixtures and compare pointwise results, plus all 187 prior tests and
   the 178 embedded component tests.
10. Mutation campaign: temporary independent motor mutations and record
    SIM-02 remaining mutants separately, including exact patches and
    equivalent justifications. Do not mark O-4 closed.
11. Rustfmt, Clippy strict debug/release, workspace tests debug/release,
    strict rustdoc, RISC-V and Xtensa builds, exact candidate CI.
12. Deliver report, test counts, numeric residuals, mutations, limitations
    and independent verdict; no merge or SIM-04 authorization.

Only the maintainer may authorize SIM-04 or merge.
