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

## SIM-04c — explicit mechanical constraint fixtures

- The constrained plant uses the qualified mass matrix and the scalar
  compliance J M^-1 J^T under its existing conditioning guard. Add the
  computed reaction once to the correct generalized force and reevaluate
  mechanics; reject nonfinite results or constraint residual beyond
  1e-10 on a max(1, magnitude) scale. Do not repair incompatible initial
  velocities or silently project a mechanical state.
- Anchor: J=(1,0), imposed axle speed and acceleration zero. Supply the
  computed reaction as a separate external horizontal force at the axle
  (fixed-pivot fixture). Ground H excludes that external force; this is
  not a slipping or grounded wheel-contact repair model. Initial axle
  velocity must be exactly zero.
- Jam: J=(1/r,-1), imposed relative rotor rate and acceleration zero.
  Both dynamic motor torques remain evaluated, at the exact prescribed
  zero relative rate after verifying state compatibility. The fixture
  reaction is an additional internal wheel/body torque pair; it does no
  work on the constrained relative coordinate. The axle can still move.
  JamMonitor implements signed-command magnitude >=1 rad/s, actual
  speed magnitude <0.01 rad/s and uninterrupted >=10 ms persistence,
  latched as a fixture diagnostic. The integrator schedules this deadline
  in an imposed jam segment and records it in `Advance::jam_mismatch_ns`.
  Use `advance_monitored_jam` with a caller-owned `JamMonitor` across
  contiguous command segments to retain uninterrupted persistence and the
  latch. Reset the monitor explicitly for a new fixture; this is not motor
  hardware telemetry or a scheduler fault.
- Ideal: common-mode prescribed relative rate and constant acceleration
  segment, rate evaluated at each RK stage. Require an enabled driver,
  configured slew limit, normalized rate <=15000 STEP/s, state-speed
  compatibility and both supplied torque envelopes. Separate passive
  torque from the required per-wheel electromagnetic reaction; reject
  infeasible demand instead of clipping the reaction or forcing speed.
  No synthetic dynamic phase is emitted, advanced or resynchronized.
  An infeasible intermediate stage produces a transactional integration
  error, not a purported feasible trajectory. SIM-04e adds a one-tick
  diagnostic bracket for observed torque/envelope loss, without committing
  a post-infeasibility state.
- All three use the existing contact classifier. The separate anchor
  fixture is not a contact model for the hanging pendulum N2.
- Analytic F1 projected equations independently check signs, reaction,
  power, motion and integrated work; explicit tests reject inconsistent
  velocity, acceleration, disabled ideal driver and infeasible torque.

## SIM-04d — event queues and independent inhibition

- Host-only scheduler accepts explicitly scripted observation outcomes
  (missing, dropped, invalid, accepted), not IMU values or PID output from
  production. Acquisition, delivery, serial entry/projection/completion,
  transport/application, disturbance and independent inhibit have separate
  integer-nanosecond events. Periodic acquisitions use the existing rational
  deadline helper. Nonnegative delays are explicit inputs; equal-time
  acquisition is unique, queued delivery ordered, callbacks non-overlapping.
- The scheduler mirrors the qualified production timing boundaries: floor
  ns to us, inclusive 250 us estimator and control budgets, age expired
  strictly above configured maximum (anchor is accepted acquisition,
  not delivery or completion), gyro episode expires at exactly 500 ms.
  A continuing scripted gyro episode cannot renew its origin. Test fixture
  construction assumes already-armed, independent authorization; real reset,
  estimator readiness, first-zero cycle and gyro authorization remain SIM-06.
- External watchdog is scheduled even without samples and checked before
  queued work, including during a synthetic callback. Latch inhibits pending
  and later demands, including a coincident transport event. Serial callback
  completion can still be recorded, but never refreshes an expired anchor.
  Newer accepted generations supersede pending older transport results.
- The drive boundary integrates with previous inputs then discards a
  coincident STEP on external inhibit, without increasing the phase count.
  A separate right-continuous sample reflects applied loads and commands.
  Contact stops the trajectory; load changes do not inject impulse. Queue
  and time errors are explicit, rejected scheduler/drive advances are
  transactional. Scheduler clone-on-advance is a host simplicity choice,
  not a real-time or memory budget guarantee.
- Tests: 10000 rational periods at each of 416, 208 and 833 Hz, deterministic
  delivery jitter, 109 us compute, 250/251 us boundaries, dropped/missing
  observations and invalid intervals, expiry mid-cycle, expiry/transport
  tie, serial queue, exact gyro expiry, and expiry/STEP tie with the actual
  drive. The real production callback remains deferred to SIM-06; this
  timing fixture cannot qualify the production wrapper by itself.

## SIM-04e — numerical and mutation consolidation

- Separate F1/F2 energy, momentum, signed contact, exact normal/adhesion/
  clearance/guard equality and numeric residual/overflow tests; asymmetric
  motor pair including distinct passive detent phase/smoothing, external
  loads, yaw constraint, work and stored energy.
- F5a/F5b and guard-only reference event roots by independent Cash-Karp
  integration with analytic contact indicators, both release signs. The
  separate hanging-pendulum oracle is scalar contact-free velocity-Verlet,
  compared with the explicitly anchored geometry-probe fixture (not a
  physical below-ground trajectory). Duration 60 s and drift gate 1e-6 J.
- F6 nonsmooth phase/speed cases at several initial axle speeds, step-size
  and independent reference comparisons; a sampled electrical excursion
  above pi/8 in a trial triggers subdivision, or explicit UnresolvedEvent
  at the minimum tick. This is a conservative numerical guard, not a proof
  against every possible unsampled crossing-and-return.
- New disposable mutation campaign: 18 O-4 family representatives
  reconstructed from the independent report, 21 m-1 representatives and
  temporal counterexamples. Exact Claude archive patches were not available
  here; the reconstructed campaign is not evidence that every independent
  patch identity has been replayed. Keep both equivalent O-4 cases and the
  five R1 equivalent well variants documented in the independent reports.
  A compiler failure never counts as a behavioral kill.

## Remaining before SIM-04 qualification

- Independently demonstrate the M3/M5 event roots, N1 nonsmooth accuracy,
  remaining stiffness/high-rate stress and N2 separate hanging pendulum,
  full independent constraint qualification including feasibility event roots,
  full dynamic A2 and independent slew-rate qualification, timed warning
  transitions and exact persistence event emission, complete independent
  T1 scheduler qualification (production callback deferred to SIM-06).
  No controller adapter or IMU model is implemented.
- Explicit numerical event safety for crossing-and-return, including
  stage-bound uncertainty rejection beyond the initial stage checks.

## SIM-04-R1 development corrections (pending independent qualification)

- An edge produced by the STEP clock advances executed phase even if the
  terminal ramp rate is exactly zero; an independently inhibited edge is
  still suppressed. The public manually authorized pulse API retains its
  nonzero signed-rate requirement.
- Constant torque-curve segments return the exact common knot value, not
  a rounded weighted sum. This prevents artificial limiting-curve changes.
- For an otherwise acceptable RK4 trial, two additional half-step trials
  provide a state-discrepancy estimate and intermediate trajectory samples.
  The coarse RK4 state and work remain the accepted solution if the checks
  pass. The local allowance is 1e-7 SI times the fraction of the requested
  segment, subject to a bounded roundoff floor. A sampled transition, large
  phase excursion, a predicted interior minimum of contact/guard margins
  consistent with crossing, or excessive state discrepancy causes
  subdivision or explicit unresolved-event refusal at one nanosecond.
  All RK4 trials count against the existing budget. These sampled numerical
  estimates are not a rigorous interval enclosure for arbitrary models;
  the independent grazing/stiffness campaigns remain necessary.
- The exact N01, N02 and N06 motor mutations from the supplied independent
  archive are included in the permanent mutation script. The other exact
  campaign results and temporal survivor coverage still require review.
- Fault latching records each discarded waiting observation with its
  original acquisition timestamp. No queued observation can re-enable
  the driver after a latched fault.
- O-4 and m-1: replay the exact independent mutation scripts (not merely
  the reconstructed families), verify all survivors are detected and
  independently close the observations. m-6 adds the exact numerical
  boundary test.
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


## Independent SIM-04 qualification mandate

Qualify the exact PR #8 head and tree, not an earlier green candidate.
Use the frozen SIM-01-R2 design, SIM-02 and SIM-03-R1 accepted baselines.
Do not modify the candidate or use hardware. Keep PR Draft and do not
merge or enter SIM-05. Report PASS/FAIL/BLOCKED per control and preserve
replayable evidence separately from user-facing documentation.

1. Integrity, exact Git identity and all prior test names (230 at SIM-04d;
   historical embedded 178). Check unchanged embedded crate trees and
   frozen design and qualified mechanical/motor algebra.
2. M1/M2 differential replay, independent mass solve, power, energy and
   momentum; include numerical residual/overflow, both contact directions,
   equality and asymmetric envelope cases.
3. M3/M4/M5: independent nonlinear trajectories/first roots, fixed-pivot
   oracle, supported boundary sample and diagnostic invalid side, mirror,
   energy/work; compare contractual tolerances including first-event time.
4. N1/N2: independent converged higher-order solver across smooth and
   nonsmooth cases; stiffness and high-rate classification, refused
   unresolved crossings, separate hanging pendulum 60 s. Challenge
   sampled-stage event guard with crossing-and-return; do not waive
   unsampled cases or claim a mathematical proof not demonstrated.
5. A1: independently reproduce exact STEP counts, signed reversals and
   enable/disable, slew knots, command-phase travel and tick rounding.
   A2: continuous unloaded rotor ramp, passive work, jam, ideal feasibility,
   strict warning and half-open well, 10 ms persistence, reset and
   no retroactive pulse. Include SIM-03-R1 represented-boundary erratum.
6. T1 scheduler: 10000 periods per frequency, integer ns/floored us,
   latency, serialization, invalid/missing/dropped samples and exact age,
   gyro and deadline boundaries; expiry mid-call, transport/STEP ties,
   no renewal or resurrection. The actual production adapter and IMU
   remain SIM-06/SIM-05 respectively, not implicitly qualified.
7. Replay temporary mutations from the exact archived SIM-02 O-4 (18
   distinct non-equivalent plus two justified equivalent) and SIM-03/R1
   m-1 campaigns; identify all survivors, independently justify
   equivalence, compare with the developer reconstructed campaign and
   add temporal mutants. Do not equate representative patch counts
   with exact independent replay. Missing archive is BLOCKED, not PASS.
8. Rustfmt, Clippy strict debug/release, debug/release workspace tests,
   strict Rustdoc, RISC-V and Xtensa builds, exact GitHub CI; report
   numerical maxima and all residual observations versus frozen limits.

## SIM-04-R2 — differential contact-event correction

The R1 independent replay confirmed M-1, M-3, the N1 state accuracy and
m-1/m-7/m-8/m-9. M5/N1 still failed on grazing adhesion excursions.
R2 keeps the 2 ms public maximum and the frozen M5 tolerances. For free
stepper segments with a passive model the effective maximum is 100 us,
including when 2 ms is requested; the requested maximum remains unchanged
for purely mechanical and other segments. Step and trial counts describe
the actual subdivision; all probe trials consume the same budget.

The near-contact predictor searches a wider neighborhood of the fitted
parabolic minimum and adds a curvature-dependent uncertainty allowance.
This is a sampled numerical guard, not a proof of a continuous enclosure.
Do not infer universal detection of arbitrarily narrow excursions.

Permanent regressions use the exact R1 archive initial conditions A, C,
D and E (the remaining failure of the independent experimental patch).
The optional DOP853 oracle `scripts/sim04-r2-oracle.py` reproduces their
first unsupported ticks: 1693965, 313379, 314143 and 164016 ns, respectively.
The two independent reference resolutions agree within 0.1 ns. Additional
tests cover the six non-equivalent m-10 mutations and the passive
subdivision budget. Requalification is limited to Q01/Q05/Q06, targeted
mutations, and exact-candidate CI; earlier verdicts remain subject to the
differential integrity check.

## SIM-04-R3 — extend the free stepper substep cap

The independent R2 replay found zero missed events across the original
220172 grazing cases. It identified a separate failure for F2 + F6 without
a passive model when the requested maximum reached 1 ms or more. R3 applies
the same internally enforced 100 us maximum to every free stepper segment,
regardless of the presence of passive torque. The public 2 ms limit,
mechanics-only steps, tolerances, equations and budget accounting remain
unchanged. The exact F2/F6 reproduction and independent root are permanent
regressions. A coarse request now has the same cost as a 100 us request for
free stepper dynamics; the independent R2 sample reported about 50% more
trials than uncapped 2 ms for this configuration, not a wall-clock benchmark.

The R2 independent review considers m-10 closed. The separate observation
m-11 remains open: brief ideal-mode torque infeasibility may be missed or
bracketed late, including at the default step with synthetic passive torque.
R3 does not modify ideal-mode constraint handling. Do not rely on that
combination for transient feasibility qualification until m-11 is addressed.
This is a documented limitation, not a waiver of the frozen contract or a
claim of universal event detection. No SIM-05 work is authorized by R3.
