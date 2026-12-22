# balance-control

Hardware-independent, integer-only, allocation-free pitch control for a
two-wheel self-balancing robot. It never writes motor or IMU registers.

## Two explicit interfaces

- `BalanceController`: legacy trusted fused-input PD/PID path. Its `Attitude`
  input has no estimator lifecycle, qualification, or geometry checks.
- `EstimatedBalanceController`: owns an `AttitudeEstimator` and the existing
  controller; accepts coherent `InertialSample` observations. The PID law,
  motor polarity, saturation, external derivative, first-cycle zero and
  integral reset contracts remain those of the legacy controller.

The latter does not accept a caller-constructed `ControlEstimate` as authority.
Its diagnostics are copies, and it exposes neither inner state machine
mutably. For control, it extracts the 56-byte projection once per accepted
armed sample, not the full diagnostic snapshot.

## Configuration and lifecycle

Specify `Config`, `EstimatorConfig`, calibration, mounting and
`EstimatePolicy` explicitly. The lateral limit is the absolute body-Y up
component in Q30 (sin of lateral inclination), strictly below 1. The pitch
limit is positive and strictly below 90 degrees; upright hemisphere and
nonsingular extraction are independently required. These are caller-chosen
envelopes, not physical limits inferred by the software.

Controller intervals must be a subset of estimator timing: at least its
minimum and no greater than its normal maximum (hard maximum only with
authorized gyro-only continuation). Watchdog age must be at least the maximum
controller interval and no greater than the estimator hard maximum. Leave
real processing and scheduling margin between the nominal sample interval
and the watchdog; exact-age boundaries are inclusive, but the previous
command may expire while processing the next one.

1. Begin stationary initialization, and submit real coherent samples with
   explicit immobilization evidence. Then feed samples through `update`
   while disarmed to establish reference readiness (200 ms).
2. Request `arm` with the current monotonic time and an explicit
   `ArmAuthorization` caller assertion. This assertion cannot prove actual
   qualification. Arming requires Valid, reference-ready, fresh, upright,
   nonsingular data within the configured lateral and pitch limits.
3. Each subsequent accepted sample is passed to the existing PD or PID using
   actual timestamps and the projected angular rate. The first accepted
   cycle returns zero; interval checks also cover the arming anchor.
4. `EstimatedCycle::Command` is a software demand only. `Dropped` does not
   return a motor command, even zero; `Observed` is a disarmed observation.
   The external motor integration must inhibit on errors, disarm, reset,
   watchdog expiration or loss of the independent runtime safety gate.
5. Call `watchdog(now_us)` independently of sample arrivals. It checks the
   last successfully accepted command/arm anchor and the absolute gyro-only
   episode age, including between observations. A late new sample cannot
   hide expiry. Duplicates and short observations cannot refresh these.
6. Repeated arm while already armed only checks existing watchdog state.
   It does not reset PID or estimator history. Disarm preserves the latched
   supervisory fault and estimate history. Explicit reset clears both state
   machines and requires fresh stationary initialization. Calibration changes
   latch a fault and clear old attitude; reset retains the new calibration.

Gyro-only continuation is opt-in and requires qualified estimator bounds
plus the policy assertion; no new arm in that state, even with a budget.
The estimator owns the numerical error budget (1.1 degrees), episode
requalification and 500 ms limit. The wrapper checks the same episode origin
against wall time and never renews it. A recovered Valid estimate can
continue while confidence ramps but cannot newly arm until reference-ready.
The estimator's bound is conditional on the last reference, not a physical
attitude guarantee. Authorization must be disabled until those assumptions
are independently established.

## Timing and future neural supervisor

The update clock callback must read the real shared monotonic microsecond
clock on every invocation, not return a constant entry timestamp. In armed
cycles, readings at entry and after estimator/control projection enforce
the unchanged 250 us estimator budget, including dropped observations.
A third reading before returning a command checks watchdog and clock
again, then enforces the separate 250 us entry-to-final-check software-cycle
deadline (including supervision and PID). Both boundaries are inclusive.
If existing clock, freshness or episode checks fail, their fault takes
precedence; otherwise a late result is suppressed, `ControlDeadline`
latched and the PID reset. No return of a late first zero command either. This is an observed deadline check, not a
preemption facility: an independent scheduling/motor watchdog remains a
firmware responsibility. The PID and output transport also need their own
integrated period qualification.

Cold first execution and cold recovery paths previously exceeded 250 us.
This library has no ESP32-specific linker placement or cache prewarming:
the actual firmware must qualify all paths before physical arming.
The independent R8 synthetic-input bench qualified the ATT-08-R2 SRAM
placement: nominal PID chain median 108.6 us; maximum 124.7 us with 32 KiB
instruction-cache pressure applied on alternate periods (not every period). No flash/cache dependence was identified on that
bench's nominal control path. See the [application linker-hook reference](../../integration/esp32-s3/README.md)
and [qualification summary](../../docs/attitude-qualification.md). These
observations are not a WCET or physical control-loop certification. Recheck
at 240 MHz with the actual image, interrupts, driver, sensor and neural load.
The future
neural supervisor must not bypass any eligibility gate, nor delay the
critical path; no neural inference or neural authority is implemented here.

Acceleration hints pass through the existing estimator contract. The
default rejects all aids. A qualified source must supply acceleration at
the IMU point in the body frame (including lever-arm terms, excluding
gravity) with a defensible timestamp and error bound. No wheel model,
no automatic command-derived hint, and no inferred physical qualification
are introduced. The synthetic D3 integration exercises that interface,
not actual motion stability, wheel slip, or vibration safety.
