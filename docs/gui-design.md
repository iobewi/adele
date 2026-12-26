# GUI-00 — Adèle portable web viewer

Status: GUI-01-R1 design candidate, submitted for differential independent review.
Addresses M-1 to M-3, G-1 to G-7 and O-G1 to O-G5 from the GUI-01 audit. The contract
below and the [v1 schema](gui-state-v1.schema.json) become the frozen GUI baseline
only after maintainer acceptance. No runtime is implemented in GUI-01.

## Baseline and scope

- Qualified SIM-00: `2bf016f3e945b1e36f9140e8e0c421645c54256c`.
- SIM-00 merged into main: `cf6adb46377c04e2d267cdd5a75fe368aff34951` (PR #8).
- Existing [simulation contract](simulation-design.md) and
  [qualification handoff](simulation-sim10.md) remain authoritative.
- Host-side, browser-based observer of the same robot state from simulated,
  real or recorded observations. No changes to qualified embedded crates,
  simulator behavior, gains, numerical schedules, thresholds or safety gates.
- Rust host and simulation; TypeScript browser; Three.js/WebGL rendering;
  STEP tessellated offline into GLB (metres). No ROS 2, DDS, Gazebo, desktop
  wrapper or browser-side physical model. Dependencies are bundled locally.
  ROS integration is not a GUI-00 deliverable or dependency.

## 1. Architecture and data ownership

```text
simulated sensor -> qualified production estimator ---+
real IMU --------> qualified production estimator ---+-- producer -> state v1
emitted STEP counters / installed wheel geometry -----+      |
recorded state v1 ------------------------------------------+
                                                             |
                         one selected source -> Rust host -> WebSocket -> browser
```

The same logical state interface, schema, validation, renderer and graph
pipeline apply to every selected source. Source identity is explicitly carried by `source_kind` in every state frame
and is immutable for a stream epoch. It is displayed as real, simulated or
replay, never used to select a pose algorithm. Software/configuration
provenance belongs to the recording manifest in GUI-07. Source switches clear pose, graph segments, timing and validity.
Real-source GUI-00 is strictly read-only; the future real telemetry producer
may be outside the host and may use a different upstream transport.

The public production `AttitudeSnapshot` is the authoritative attitude
projection; the GUI must never run another attitude estimator, normalize Q30
back into Q40, or access simulation truth. Raw acquisitions and optional
emitted STEP counts travel in the same frame and are supplementary evidence,
not a second pose feed. Nothing from the GUI is fed into the estimator or
controller. Never serialize the entire simulation `Trial` or `Trace`.

### Integration boundary reviewed at GUI-01

- `crates/attitude-estimator/src/estimator.rs`: `snapshot()` provides the
  last accepted sample and current lifecycle/fault as separate information;
  `control_estimate()` is the lighter control-facing projection, not the
  diagnostics API. Private Q40 and calibration internals are excluded.
- `crates/balance-sim/src/control_adapter.rs`: `Adapter::snapshot()` returns
  None during pending simulated callback latency. Do not query or expose
  the post-callback snapshot early, stamp it with a new acquisition time,
  or turn None into a valid zero attitude. At a busy publication instant,
  use the latest **committed** snapshot, captured at the last completed
  production event, independently of whether that snapshot has ever been
  published. Update this bounded observation cache at every committed
  initialization/lifecycle/completion event, before any subsequent entry
  (including equal-time events); do not rely on sampling `snapshot()` after
  `advance_boundary` when a new callback can already be pending. At a busy
  instant keep the cached committed projection with its original accepted
  timestamp; before any snapshot exists publish uninitialized/no sample.
  A callback suppressed after inhibition must not publish its speculative
  result; the inhibition event itself must be observable without waiting for
  callback completion. Capture committed fault transitions even if the
  optional acquisition is late or malformed.
- `crates/balance-sim/src/closed_loop/trial.rs`: the existing batch API runs
  the qualified event loop to completion and traces mix observations,
  events and ground truth. GUI-02 needs a passive host-side observation seam
  at the actual initialization, delivery, completion, supervisory and
  terminal event boundaries. Use the adapter's absolute monotonic event
  clock, converted from ns to µs by floor (same as `inertial_sample`); never
  mix it with `Trace.time_ns`, which is relative to release. Legacy `Trace`
  omits initialization and records acquisition rather than delivery, so it
  is **not** a sufficient source for reconstructing the committed state.
  Legacy trace import/re-estimation is outside v1. The seam must expose only
  a typed projection of public sensor/estimator/operation data, not a
  whole Trial, Trace, State, physical stop reason, or plant reference; no
  access to truth from the host adapter. It must not alter ordering, invoke
  a second estimator, or use wall clock/render ticks to step physics.
  Any additive simulator API must preserve headless execution and existing
  proofs. Full snapshot extraction at commit is host-only instrumentation;
  future real instrumentation must be independently timing-qualified.
- `InertialSample` supplies sensor-frame specific force, angular velocity
  and acquisition time; `Measurement` distinguishes unavailable reasons.
  Capture the delivered InertialSample at the delivery boundary, retaining
  its original acquisition timestamp, not from physical state or inferred
  from the trace. A missing scheduled delivery must not cause fabricated
  raw data; the old raw sample may age out, or the block may be null.
- Real producer: obtain the same snapshot at the completed control event
  with the same sample clock. Optional diagnostic capture must be bounded and
  nonblocking; actual embedded instrumentation/timing qualification is outside
  GUI-01. GUI-02 implements a host-side real-source ingress contract and
  synthetic/recorded producer stub using the same schema; actual firmware
  integration, transport and timing qualification require separate maintainer
  authorization after GUI-00. No hardware connection or motor operation is
  authorized here.

## 2. State v1 — one complete message, no patches

Normative structural definition: [gui-state-v1.schema.json](gui-state-v1.schema.json).
All named fields are required; nullable fields explicitly encode absence.
Unknown properties or versions are rejected (including truth, position, yaw,
world wheel speed and actuator torque). The v1 schema is revised before its
initial freeze; after acceptance any incompatible change requires a new
version and explicit compatibility handling. JSON uses UTF-8. Numeric
lexemes MUST match `0|-?[1-9][0-9]*` in full: no fraction, exponent,
leading plus/zero, negative zero, strings, NaN or Infinity. Both producer
and receiver must reject noncanonical number tokens and duplicate object
keys (including equivalent escaped names) **before** lossy conversion into
JS Number or Rust typed JSON. A lossless lexical gate/tokenizer must check
integer range against ±(2^53-1) before conversion; JSON.parse or JSON Schema
alone is not sufficient. Then validate structural schema. No bitwise
narrowing of timestamps in TypeScript. Whitespace and key order are not
canonicalized requirements.

| Field | Meaning |
| --- | --- |
| `version` | 1 |
| `stream_id` | Opaque epoch identifier, not source identity; fresh on producer reset, source switch, replay seek or reconnect |
| `sequence` | Starts at zero at epoch creation; strictly increases for each emitted frame per connection (including permitted pause/end heartbeats); gaps permitted |
| `source_kind` | real, simulated or replay; immutable within an epoch and authenticated/selected by the host, never inferred from other values |
| `time_us` | Source monotonic time of frame capture, microseconds, in the same clock domain as nested sample times |
| `run_state` | running, paused or ended; selected source/playback lifecycle, not estimator or robot arming state |
| `end_reason` | null until ended; terminal source reason, not proof of motor inhibition |
| `operation` | Observed software control status and stop reason, independent of attitude and source lifecycle |
| `attitude` | Current estimator lifecycle and last accepted projection, always present |
| `acquisition` | Latest delivered raw acquisition in sensor axes, or null |
| `wheels` | Optional coherent pair of cumulative emitted STEP counters and geometry, or null |

### Example: an upright accepted frame without raw telemetry or wheel counters

```json
{
  "version": 1,
  "stream_id": "session_01",
  "sequence": 0,
  "source_kind": "simulated",
  "time_us": 1000000,
  "run_state": "running",
  "end_reason": null,
  "operation": {
    "state": "armed",
    "stop_reason": null
  },
  "attitude": {
    "state": "valid",
    "fault": null,
    "sample_time_us": 999000,
    "up_q30": [
      0,
      0,
      1073741824
    ],
    "upright_hemisphere": true,
    "pitch_mdeg": 0,
    "pitch_rate_mdeg_s": 0,
    "corrected_gyro_mdeg_s": [
      0,
      0,
      0
    ],
    "raw_score_q16": 65536,
    "effective_score_q16": 65536,
    "reference_ready": true,
    "gyro_only_budget_available": false
  },
  "acquisition": null,
  "wheels": null
}
```

This is a synthetic schema example, not a measured or qualified trajectory.

### Attitude mapping

| Field | Production mapping / units |
| --- | --- |
| state | EstimatorState as uninitialized, initializing, valid, gyro_only, invalid |
| fault | Current EstimatorFault category, lower snake case, or null; payload of a nested fault omitted, full diagnostics remain in existing producer tooling |
| sample_time_us | Last accepted AttitudeSnapshot.sample_time.us(), or null; never publication time |
| up_q30 | AttitudeSnapshot.up_q30, signed Q30 (divide by 2^30) |
| upright_hemisphere | AttitudeSnapshot.upright_hemisphere; copy even close to the equator (Q30 rounding may hide the sign of internal Q40) |
| pitch_mdeg / pitch_rate_mdeg_s | AttitudeSnapshot.pitch_and_rate when Ok; both null for absent projection or NearSingularity |
| corrected_gyro_mdeg_s | AttitudeSnapshot.corrected_gyro_mdeg_s in body axes |
| raw_score_q16 / effective_score_q16 | Native inclusive 0..65536 reference scores (not probabilities or calibrated uncertainty) |
| reference_ready | Native reference readiness, not permission to arm |
| gyro_only_budget_available | Native conditional availability, not permission to arm |

For faults, map the nine current top-level EstimatorFault variants one-to-one
to the schema categories. The retained Invalid snapshot may contain a
previously accepted value, with its original epoch and sample time, for
diagnostics only. Never mark it valid. No accepted sample means all projection
fields null, scores zero and both readiness booleans false.

### Operation and terminal reason mapping

These fields are descriptive observations, not command authority or proof of
physical motor state. `operation.state` is one of:

| State | Evidence |
| --- | --- |
| unknown | Producer does not have reliable software control status; stop_reason null |
| disarmed | Explicit observed disarm, with null or actual last stop reason |
| armed | Explicit observed software arming, stop_reason null; not proof of motor energization |
| inhibited | Explicit latched fault or inhibition observed at the control/supervisor boundary; stop_reason required (unknown if reason is unavailable) |

A real producer derives status from the actual controller/supervisor,
not from pitch, reference readiness, requested velocity or missing samples.
For simulation use the observed arm/disarm and `Event::Inhibited(Fault)`
or equivalent committed adapter state. An inhibition is visible at the
actual latch boundary, even during a pending callback. Do not expose a
private speculative controller state while busy. Retain the last
authoritative inhibition/stop reason until explicit observed disarm/reset
or authorized rearm; reset changes epoch. Unknown status never becomes armed
or inhibited by inference.

Map the publicly observable causes as follows:

| Native observation | stop_reason |
| --- | --- |
| Adapter Fault::Watchdog or actual independent firmware watchdog inhibit | watchdog |
| Fault::ExternalInhibit or observed equivalent external inhibit | external_inhibit |
| Production(EstimatorDeadline) / Production(ControlDeadline) | estimator_deadline / control_deadline, respectively |
| Production(Estimator(_)) | estimator_fault (specific estimator category remains in attitude.fault where published) |
| Other production/firmware controller faults | control_fault |
| Other adapter faults causing inhibition | adapter_fault |
| Explicit operator-requested disarm/stop | operator_stop |
| Observed inhibition without a known cause | unknown |

The simulator may use model-only guards internally; publish only the actual
common inhibition event and reason category, never Contact/Slip,
InfeasibleTorque, exact physical state or model-derived sensor substitutes.
A physical termination without observable controller status cannot invent
one: mark operation unknown, and classify the source end as protection if an
actual protection stop is reported, otherwise unknown/source_error as
appropriate. The host may not invent firmware faults from communications
loss.

`end_reason` is null for running/paused, required for ended: completed
(normal scenario horizon or normal source completion), operator_stop
(explicit session stop), protection (actual latched protection termination),
source_error (source execution/capture error), recording_end (replay EOF
without an original terminal record), unknown (terminal reason unavailable).
The source ending does not imply the robot has disarmed, including real
recording termination. If a protective inhibition ends a simulated run,
publish its actual operation.stop_reason and end_reason=protection; an
end_reason of protection is incompatible with a current observed armed
state (do not promote old armed data to current status after protection).
Normal horizon is completed, not an invented stop of the physical motors.
Retain the terminal state in heartbeat frames. Faults and normal ends must
not be conflated.

### Acquisition mapping

Raw specific force in micro-g (1 g = 9.80665 m/s²) and angular velocity in
millidegrees/s are copied from the coherent `InertialSample` before calibration,
in sensor-frame axes, with its own `sample_time_us`. They are not corrected body
linear acceleration; specific force includes the gravity reaction. Both
measurements have status available/missing/saturated/invalid; value is a
three-component vector only for available. A late acquisition can be older
than the latest accepted snapshot; it can also regress relative to the
previous delivery or report a future acquisition timestamp. Preserve the
actual raw timestamp if representable; classify such an optional block as
out of sequence at reception (see §4), without discarding the committed
attitude or fault. It must not be joined to the snapshot by inventing an
equal timestamp. Display these vectors separately and label sensor axes.
A real device may supply only attitude; acquisition is then null.

### Wheel mapping: optional, not measured motion

- Both wheels share `sample_time_us` for the counter capture. Each carries
  `emitted_steps` (signed cumulative STEP pulses physically emitted by its
  pulse-generation interface, not requested pulses or motor feedback),
  installed `radius_um` and configured effective `steps_per_revolution`
  (external STEP pulses per mechanical revolution including microstep/gear
  configuration, not driver interpolation). `track_width_um` is wheel-centre
  separation. All dimensions positive; actual configured geometry must be
  provided by the producer and never inferred from rendering meshes. V1
  supports integer external pulses per mechanical revolution (the current
  direct-drive model); if a future noninteger gearbox ratio cannot be
  represented exactly, the entire wheel block is null, never rounded.
  A rational representation would need an explicitly reviewed extension.
- Positive counts mean forward wheel rotation relative to the body, using
  the equivalent +Y convention for both wheels irrespective of motor wiring.
  Counters share the epoch; initial offsets arbitrary. Reset, overflow, or
  geometry/microstep change requires a new epoch, never a silent wrap.
- Null if either counter, coherent capture or required configuration is
  unavailable. Do not integrate the requested rate or the trace's
  executed_steps_s to fake pulse counts; use the actual STEP event boundary
  only where a trustworthy common producer can expose it. F1/F6 need not
  pretend to supply independent wheel measurements.
- `2*pi*delta_steps/steps_per_revolution` estimates rotor rotation relative
  to the chassis; times radius gives a relative arc length only. In planar
  no-slip, no-missed-step conditions, absolute wheel rotation also includes
  chassis pitch change (SIM-00: psi = phi + theta). Do not report the arc
  alone as displacement. Slippage and lost synchronism break this model.
  The qualified IMU observes tilt, not absolute heading or position; gyro
  drift and double integration of specific force cannot recover them reliably.
- GUI-06 may introduce an independently tested producer-side motion
  estimator using IMU, counters and dimensions, with explicit provenance,
  availability and uncertainty, via a separately approved schema version.
  V1 has no position, inferred speed, heading or rotation-as-measurement
  fields. The browser does not implement motion fusion or integrate a trajectory.
  At most show command-derived *relative* wheel rotation, clearly labelled.

## 3. Coordinate and rendering contract

Body and simulation world follow SIM-00: right-handed X forward, Y left,
Z up; body origin at axle centre. Positive pitch is right-hand about +Y,
nose down. At upright the reported up vector is [0,0,2^30]; positive
planar pitch gives negative body X up component. Display pitch in degrees
by dividing mdeg by 1000; derive no substitute pitch from sensor samples.
Three.js scene basis is right-handed Y up: map body/world coordinates
(x,y,z) to (x,z,-y), a proper rotation (determinant +1). Apply exactly once
to the offline GLB or its mounting transform. A deterministic tilt-only
orientation maps the reported body up vector to world up by shortest
rotation, with a fixed +X axis for an exactly antipodal vector; yaw is a
display gauge, unavailable as an estimate. Model origin stays at the
display axle origin; no fabricated translation. For planar tilt other than the exactly antipodal case the result
must agree with Ry(theta) in the simulation's coordinate convention; at the
antipode the fixed visual gauge is intentional and is not an observed heading.
Do not use the scalar pitch alone to render lateral or inverted attitudes.
Accept a finite nonzero Q30 direction within 2e-8 of unit norm after
division; renormalization is purely a render operation, never estimator input.
An invalid vector rejects the core attitude frame, including zero and
materially nonunit vectors. Correct hemisphere flag remains authoritative
near rounding ties. GUI-05 must implement the exact +X antipodal exception
explicitly, not rely on Three.js's default antipodal axis. Near the antipode
small Q30 differences can change the displayed *gauge* heading drastically;
label yaw as unobserved, do not infer turns from this change. Test both sides
and the exact antipode without smoothing back into the estimator.

STEP preprocessing GUI-04 requires the maintainer-supplied simplified STEP
(not yet in the repository); document asset/hash, units, axes, axle pivot,
body/wheel separation and tessellation settings. GLB is rendering geometry
only; no automatic mass, inertia or wheel-radius identification.

## 4. Time, validity and lifecycle (normative semantic checks)

JSON Schema and the lexical gate validate the envelope first. Then apply
the checks below, in order, before displaying state. These are normative
for both Rust producer/host and TypeScript receiver, not implemented in
GUI-01-R1.

### Core acceptance, optional blocks and consistency (M-1, G-2)

1. Reject a malformed/unknown-version envelope, invalid core attitude,
   duplicate/decreasing frame sequence, changed source_kind within an epoch
   or regressing frame time_us, without advancing state or any freshness
   timer. The accepted attitude timestamp must be <= time_us and cannot
   regress within the epoch. Loss of previously accepted data on reset
   requires a new epoch. An ended epoch cannot resume. A new epoch replaces
   all display/history/counter baselines and progress timers; frames from
   retired epochs cannot revive them on that connection.
2. Repeating an accepted timestamp preserves its vector, pitch/rate, gyro,
   hemisphere and raw/effective scores. Lifecycle, readiness, fault and
   operation can change without a new sample. Do not treat such a frame as
   a new independent measurement.
3. For an otherwise valid envelope, temporally inconsistent optional
   acquisition/wheel blocks (timestamp > time_us, timestamp below that
   block's last accepted high-water mark) are unusable **only locally**:
   mark them out_of_sequence, omit them from live display/plots and retain
   their high-water marks. Do not reject or delay the core attitude,
   operational fault or terminal reason. A late delivery remains the last
   delivered raw block, not the last chronological sample. Repeated
   out-of-sequence optional data continues to be locally flagged, not
   silently accepted on the next frame. An absent/null block clears its
   display but does not clear the high-water mark. Coherent repeated
   timestamps do not add graph points. Wheel geometry changes require a
   new epoch; if a producer violates this, mark wheels unavailable and
   suspend wheel interpretation until a new epoch. A malformed optional
   block that would fail the structural schema must be replaced with null
   by the producer before emission; an invalid envelope on reception is
   still rejected. Do not fabricate numbers or rewrite timestamps.
4. Semantic consistency of the public attitude projection:
   - Validate vector norm as in §3. With z_q30 > 0 the hemisphere flag is
     true; with z_q30 < 0 it is false; at zero accept either because Q40
     rounding can hide the sign.
   - Let u=up_q30/2^30, h=hypot(u_y,u_z). The production pitch singularity
     threshold is sin(5 degrees) (rounded Q40 constant 95828752579).
     If h < sin(5 degrees)-2e-8 the pitch/rate pair must be null; if
     h > sin(5 degrees)+2e-8 both must exist. In the narrow rounding band
     accept either representation. When present, check reported pitch
     against atan2(-u_x,h) in mdeg within 2 mdeg and reported rate against
     (gyro_y*u_z-gyro_z*u_y)/h in mdeg/s within 2 mdeg/s. A present pair at
     h=0 is invalid. These are conservative consistency checks of the
     rounded projection, not replacement values or another estimator.
     Test producer exact equality to the actual public snapshot even
     inside these tolerances; no recomputation replaces production output.
   - Effective score <= raw score. Valid requires raw >=32768
     (MIN_REFERENCE_SCORE_Q16); effective may be zero at recovery ramp
     start. GyroOnly has effective zero; reference_ready implies Valid
     and effective >=32768. Retained Invalid snapshots are diagnostic and
     need not satisfy the Valid-specific readiness checks. Always copy
     the actual production scores.
   - Reject inconsistent core projection, record a data error, and retain
     only the historical old pose; never silently repair supplied fields.
     Test both signs, hemisphere contradictions, missing pitch away from
     singularity, invalid present pitch near singularity, zero-score
     Valid, valid recovery with zero effective score, and the rounding
     bands. Assert structural and exact native projection mapping using
     the actual producer APIs in GUI-02, including faults.

The M-1 regression must replay the actual LateDelivery case, with a
previously accepted raw timestamp 461538 µs followed by 454326 µs. A
structurally valid committed Invalid/clock_regression frame and its
operational fault are accepted; raw data is marked out_of_sequence and
does not extend the plot. Repeat that frame, test a future raw timestamp,
and test null/recovery without clearing high-water. A regression of the
accepted estimate itself still rejects the core; it is not raw delivery.

### Three independent clocks and two liveness timers (M-2, M-3)

- Source sample freshness uses source time only: a valid or gyro_only
  snapshot with projection and age time_us - sample_time_us <=7000 µs
  is source-fresh (7000 inclusive, 7001 stale). This is a display rule,
  not control authorization. An Invalid/Initializing/Uninitialized
  snapshot never supplies live pose, regardless of timestamp. Singular
  pitch does not invalidate a good vector. GyroOnly is degraded regardless
  of conditional gyro budget; display budget availability separately.
  Optional acquisition and wheel ages use their own timestamps and the
  same 7000 µs threshold after their block checks.
- Receiver maintains **last valid envelope arrival** using a local
  monotonic clock, and separately **last source progress** when a valid
  running frame strictly advances time_us. Initialize progress timer on
  first accepted running frame/epoch (or explicit legitimate transition
  paused -> running); repeated running time_us, new sequence, optional
  changes, host heartbeats and rejected frames never refresh progress.
  If running and no strict advance for >500 ms, mark source_frozen and
  remove live validity, even if valid envelope arrivals continue.
  Only strict actual progress or a legitimate new epoch/resumption
  clears this condition. A real source cannot report paused. Pause and
  terminal states do not require advancing source time, but must be
  actual acknowledged source/playback lifecycle transitions, not a way
  to conceal a stall. No repeated pause/resume solely to refresh timers.
- Closed socket is disconnected immediately. >500 ms since last valid
  envelope is transport_stale regardless of source progress. Invalid
  envelope arrivals are not valid heartbeats. A structurally/core-valid
  frame with a rejected optional time block is still a valid arrival.
  Recheck both timers whenever rendering or returning from a background
  browser tab. Cold start before first frame is unavailable (or
  disconnected if socket closed); if connected but no valid frame for
  >500 ms, transport_stale. No wall-clock extrapolation of attitude or
  source time. An undetected abrupt upstream loss can leave a cached pose
  apparently live for up to 500 ms after its last valid arrival/progress
  (plus UI scheduling delay); the GUI is not a safety supervisor.
- time_us comes from the source's actual monotonic event/observation
  clock, not the sample timestamp, network arrival or host send time.
  While running a real source advances that clock even with no IMU
  sample; a stalled producer cannot be masked by advancing a host clock.
  The host must not generate a new running frame or sequence by repeating
  the cached source event. It may coalesce *new* committed frames only;
  an explicitly paused/ended session may send heartbeat frames with new
  transport sequence and unchanged source time/observations. The
  receiver's frozen watchdog also covers a defective source that
  violates the publication rule.
- Default renderer target 60 FPS; source publication at nominal 60 Hz
  on the host. For a simulation the cadence selects committed events and
  never changes the qualified 416 Hz event calendar. Cache at every
  committed event, not at publication ticks (M-3). Exercise 60 s at
  416/60 Hz and multiple publication phases including 0 and 777 µs with
  the nominal latencies; require zero false stale alerts attributable
  to sampling a busy callback and verify original accepted timestamp,
  including two equal-time events and a suppressed callback. The
  actual age check must still fail truly stale data (do not raise 7000).
- Capture a fault/operation/lifecycle transition at its event, before
  next entry; enqueue it without waiting for a 60 Hz periodic frame.
  A bounded ordered transition queue must not coalesce it away; normal
  latest snapshots may be overwritten. At overflow close/drop the
  subscriber without blocking source; no delivery guarantee to a
  disconnected client. On reconnect send current committed state,
  preserving latched fault/reason, with new epoch. On responsive local
  reference host/browser, target dispatch within 50 ms of host receipt
  of committed transition (measure maximal latency, report failures and
  environment); this is a software UI target, not a real-time guarantee.
  During pause/end heartbeat interval <=250 ms on an active host. For
  GUI-05 measure mean FPS >=55 over 60 s on Lionel's documented desktop
  reference environment with one 3D view at 1080p and active telemetry,
  target 60 FPS, report percentile frame times and any lower device
  results. This rendering target does not gate simulation safety.
- Sequence gaps indicate skipped frames after sequence assignment, not
  lost sensor acquisitions. Do not claim lossless acquisition.
  Graph x axis uses each source sample timestamp, no interpolation
  across missing data, invalidity or epoch changes. Independent
  numerical proof stays in headless traces.

### Display precedence (G-1)

Evaluate the ordered table, first applicable row wins for the primary
status. Link, source lifecycle, data error, estimator state/fault and
operation/end reason are also independently visible as labelled badges
or details; a higher-priority status never erases a known fault,
inhibition or end reason. Cached diagnostics are dated and identified
as last known, not current when stale/disconnected.

| Priority | Condition | Primary status; pose |
| --- | --- | --- |
| 1 | Socket closed | disconnected; historical only |
| 2 | Connected, no valid frame for >500 ms | transport_stale; historical only |
| 3 | Latest rejected core/envelope, until next accepted core | data_error; historical only |
| 4 | No accepted frame in current epoch | unavailable; no pose |
| 5 | Running, progress timer >500 ms | source_frozen; historical only |
| 6 | Observed inhibited operation or Invalid estimator | inhibited or invalid (inhibited wins if both); historical only |
| 7 | Ended source | ended, show end_reason; historical only |
| 8 | Paused source | paused; historical only |
| 9 | Uninitialized / Initializing | uninitialized / initializing; no live pose |
| 10 | Valid/GyroOnly but source age >7000 µs | stale; historical only |
| 11 | Source-fresh GyroOnly | degraded; live tilt only |
| 12 | Source-fresh Valid | valid; live tilt only |

A known disarmed state does not invalidate a fresh attitude measurement;
label disarmed separately. Unknown operational state never asserts arming
or inhibition. Last drawable orientation can be visibly frozen and
dated; no extrapolation. Bad optional blocks have their own status
(out_of_sequence, unavailable, stale or measurement status) and do not
override the table. An epoch reset must not retain old pose. Test all
combinations of link/error, run_state, operation and estimator lifecycle
including paused+invalid, ended+disconnected, frozen+fault, and error+
transport_stale. Exercise exactly 500/501 ms, 7000/7001 µs, a 60 s
repeated-time running stream, resume and terminal heartbeat; assert
that the repeated-time stream cannot remain live beyond the boundary.

## 5. Transport and operation boundaries

- Rust host serves the bundled browser application; same-origin HTTP and
  read-only WebSocket endpoint `/api/v1/state`. One UTF-8 JSON object
  per text message, <=16 KiB, validate on both ends; reject binary messages,
  incompatible version and unexpected application messages. No client
  command is accepted on the state socket. Use bounded latest-state queues
  per observer and close slow clients instead of blocking the producer.
  Rust networking/serialization dependencies live in a separate host-only
  crate, never in the qualified embedded crates or the headless simulator's
  required dependency graph. One active source at a time; each connection
  has a fresh epoch and full initial frame, no reliance on the previous
  connection's cache. In running, wait for a new actual source capture
  after reconnect rather than relabelling an old cached event as live;
  paused/ended may use the explicitly acknowledged pinned state. If no
  new running capture arrives, the receiver remains unavailable/stale. Source_kind is set by the selected trusted adapter,
  not by user-supplied pose data. If multiple clients observe
  the same producer, their stream epochs/sequences may differ; sample values
  and timestamps must not.
- Localhost by default, no public exposure. Validate exact allowed Host
  (including port) and exact expected browser Origin (scheme/host/port)
  for every WebSocket upgrade even on loopback; reject missing, null,
  multiple or mismatched origins and unexpected Host. Restrict HTTP Host
  as well, and for future state-changing HTTP requests require the exact
  allowed Origin and authenticated simulation session; no permissive CORS.
  The GUI must identify the active source from the server-validated
  source_kind, not from a URL label. Tablet/phone access requires explicit
  configuration, authentication and HTTPS/WSS in addition to the same
  origin/host checks; GUI-02 remains loopback-only unless qualified. A
  non-browser upstream real producer is a separate trusted ingress, not
  an exception for arbitrary clients on the browser state endpoint.
- Separate simulation-only control capability for GUI-08: server-side
  simulation session selection; start, pause, reset, single-step and pace
  controls plus explicitly exploratory scenario parameters. Commands target
  one current simulation session and acknowledge actual execution or
  rejection. Reset changes epoch. No real-source command endpoint or motor
  authority; hide controls AND reject commands server-side when not a
  simulation session. Commands must not modify the frozen defaults/proofs,
  bypass faults or drive simulation with browser time. Concrete command
  message schema will be reviewed in GUI-08, not mixed into state v1.
- GUI-07 recording format: versioned JSON Lines of validated state frames
  plus separate manifest with provenance keyed by recorded stream_id
  (original source kind, software SHA, config/geometry identity where
  available). Web display capture is not a lossless raw trace. Validate
  original ordering/epoch boundaries before playback; each recorded epoch
  maps to a fresh playback stream_id and fresh transport sequence. Seek,
  reconnect or loop restart also resets playback epoch. Preserve recorded
  time_us, nested timestamps, attitude, operation and terminal cause;
  set source_kind=replay, not real/simulated. Playback pause overrides a
  recorded running frame with paused, freezes source time, and cannot
  clear estimator/operation faults. Recorded paused segments remain
  labelled paused (same-time heartbeats may be coalesced, not treated as
  advancing sample time); when replay proceeds to a recorded running
  frame, resume normally. Recorded terminal state wins over pause within
  that epoch and retains end_reason; advancement to another recorded epoch
  uses a fresh replay epoch. EOF of nonterminal recording produces ended
  with recording_end, retaining recorded operation; never assert actual
  robot stopped. Only source clock progress from recorded frames clears
  source_frozen; playback pacing must be supported with strict running
  progress at least every 500 ms, or explicitly pause and label the
  gap (no synthetic timestamps). Detailed replay speed/seek handling
  belongs to GUI-07. Replay is read-only and never a control input.

## 6. Roadmap after GUI-01

| Stage | Deliverable |
| --- | --- |
| GUI-02 | Separate Rust host crate, passive simulator seam, common real-source ingress with stub, bounded adapters and read-only WebSocket |
| GUI-03 | TypeScript browser foundations and common state decoder/validity |
| GUI-04 | STEP-to-GLB conversion and verified model axes |
| GUI-05 | Attitude-only animation using common state |
| GUI-06 | IMU/counter display and separately reviewed motion estimation |
| GUI-07 | Charts, diagnostic display, recording and replay |
| GUI-08 | Simulator-only scenario operations |
| GUI-09 | Independent final qualification (host/sim/replay; real firmware instrumentation and physical transfer explicitly deferred) |

GUI-01 independent design acceptance checks:

1. All v1 fields have explicit types, units, frame, provenance and absence
   mapping; examples validate, malformed/unknown/truth properties reject.
2. Mapping against the actual public estimator and adapter APIs preserves
   lifecycle, source timestamps, Q30 and native scores; no private state,
   physical truth or manufactured STEP count. Check pitch singularity,
   retained Invalid snapshot, clock boundaries and source reset semantics.
3. Rendering convention agrees with planar nose-down sign and remains
   source-neutral. No yaw, translation or inference of measured wheel motion.
4. Distinct capture/sample/render clocks, bounded host queues and stale
   rules do not alter any simulation/control event or safety behavior.
5. Web-only, same contract for real/sim/replay, and real viewing read-only;
   no ROS, no actual hardware or new runtime required for design acceptance.
6. Only design/schema changes; embedded crates, simulator, SIM-00 design,
   proofs, workflows and historical tests remain identical.
7. M-1 to M-3 regressions and G-1 to G-7 checks above must be represented
   by explicit acceptance cases. Validate new source/operation/end fields
   including actual control deadline, watchdog and external inhibition,
   normal end, unknown operational status and replay epoch changes. Audit
   lexical guards, optional vs core rejection, source progress and the
   exact API boundary. Do not count unimplemented runtime as a PASS.

Later runtime stages must test the actual source adapters, semantic checks,
source parity, delayed and malformed frames, slow observers, replay,
geometry and stop/fault handling. Test and qualify non-interference against
SIM-00; GUI-01 does not establish those runtime properties.

## Responsibilities and retained limitations

ChatGPT develops and runs ordinary development tests; a separate GPT
session (or Claude when available) performs independent qualification in
Lionel's environment; Lionel alone
accepts and merges. No mutation/search/validation/qualification campaigns
in CI; only normal lint, build and test jobs. No changes to CI in GUI-01.
O-17, O-18, m-2, m-3, m-4 and m-11 stay open as tracked in SIM-10. Preserve
F6 narrow margin, synthetic damping, passive-effect sensitivity and no
station keeping. Transfer to real robot remains unqualified. No neuronal
supervisor implementation, physical operation or merge in GUI-01.
