# SIM-04 — Temporal simulation (work in progress)

Base: independently qualified SIM-03-R1
`11e996e2ae93ddd779d0fa1ee45499a809b99815`, tree
`756df33d88d0144dc12219004622435c7f83bfb3`. The frozen SIM-01-R2 design
remains authoritative. No embedded source, sensor, controller, physical
identification or hardware operation is included.

## Initial milestone SIM-04a

- Fixed maximum-step RK4 on the four planar state variables. Mechanics and
  the two actuator torques are evaluated at every stage; work is integrated
  with the RK4 stage weights. Default 100 us; explicit limit 2 ms and a
  finite trial budget. Errors from the algebraic model are propagated.
- Stage/contact and motor-region checks, subdivision to a one-nanosecond
  bracket on observed changes, last-supported state plus diagnostic invalid
  side. A crossing-and-return detected within a single tick is rejected.
  This first implementation does not prove that arbitrary stiff or
  high-frequency configurations cannot have unsampled crossing-and-return;
  full event/stiffness qualification remains open.
- Motor region detection adds diagnostics only (no change to qualified
  pointwise torque or phase law): speed sign, curve segment/domain, active
  limiting curve, saturation and phase warning/well.
- Exact rational periodic deadlines and signed, fractional integer STEP
  clock for already-authorized piecewise-constant rates. Hold retains phase,
  reversal cancels pending opposite fractional progress, disable discards
  fractional progress without resetting the executed integer count.
- Common-mode drive composes the clock, qualified motor and integrator.
  External changes must delimit calls. STEP edges apply after integration
  with the preceding phase. The caller must pass the same motor/plant
  configuration used at initialization.
- Synchronism tracker records signed well crossings and continuous-warning
  persistence >=10 ms. Loss is latched until explicit synchronized
  initialization. No real stall telemetry or automatic resynchronization.
  Use the represented phase rather than rounding it to an ideal pulse
  boundary (SIM-03-R1 erratum).
- Initial tests: F1 translation (1 s and 60 s), small-angle and mirror
  growth, F1/F2 energy/power, adhesion bracket and invalid initial state,
  smooth F1/F2 and F6 hold against independently derived fifth-order
  Cash-Karp reference, integer timing, pulse count and direction, loss
  latches, exact 2^53 guard (m-6). These are tests of the initial components,
  not a substitute for complete independent SIM-04 qualification.

## SIM-04b — causal rate and unloaded rotor

- The optional slewed common-mode drive starts at zero rate and uses an
  integer signed phase accumulator, splitting at every STEP edge, target
  rate and zero crossing. Rate targets are clipped to at most 15000 STEP/s.
  Acceleration is supplied in relative mechanical rad/s², converted to
  STEP/s² and quantized down to 10^-6 STEP/s². Rate limits remain in the
  actual motor envelope, not in the electrical phase derivative.
- A noninteger target/zero crossing is reached on the next nanosecond tick;
  the last tick has reduced acceleration. The phase integral is exact for
  that explicitly discretized piecewise-linear rate (not for an arbitrary
  real-valued continuous ramp). Signed residual survives a commanded
  stop/reversal; an immediate disable clears the unexecuted residual.
- The integrator uses that causal rate at each RK4 stage, applying a
  discrete position increment only at the subsequent STEP edge. Legacy
  constant-rate drive remains available for independent timing fixtures.
- Tests use an integer quadratic oracle for the 2000 STEP/s² ramp,
  partition-invariance, immediate inhibition, reversals and clipping, and
  the continuous-phase A2 unloaded F6 ramp in both directions. The latter
  is a scalar rotor oracle, not the free planar robot or jam constraint.

## Remaining before SIM-04 qualification

- Complete and independently demonstrate M3/M5 event roots, N1 nonsmooth
  accuracy and stiffness/high-rate stress, N2 separate hanging pendulum,
  ideal feasible velocity/anchored/jam constraints, full dynamic A2 and
  independent slew-rate qualification, timed warning transitions and exact
  persistence event emission, T1 scheduler/deadline/independent watchdog
  queues. No controller adapter or IMU model is implemented.
- Explicit numerical event safety for crossing-and-return, including
  stage-bound uncertainty rejection beyond the initial stage checks.
- O-4: remaining 16 mechanical mutations; m-1: remaining complementary
  motor mutation coverage; recover exact independent mutation scripts and
  demonstrate closure. m-6 adds the exact numerical boundary test.
- m-2: large unwrapped phase origins may incur floating rounding before an
  individual STEP becomes unrepresentable; the contract's accuracy is for
  its tested displacement/origin fixtures, not arbitrary enormous origins.
  m-3: error naming remains as already independently reviewed.
  m-4: zero current with a nonzero synthetic curve is not a measured motor
  operating point; no universal current-torque scaling is implied.
  m-5: the mutation runner now uses a disposable workspace copy; m-6 also
  has an explicit boundary mutant in the campaign.

Do not mark SIM-04, full A1/A2, M3-M5, N1/N2 or T1 qualified until all
applicable contract tests and independent qualification are complete.
PR #8 remains Draft; no SIM-05 or merge.
