# GUI-00 — Adèle portable web viewer

Status: GUI-01 design candidate, submitted for independent review. The contract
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
pipeline apply to every selected source. Source identity (real, simulated,
replay and provenance) is session metadata only, never a selector for pose
calculation. Source switches clear pose, graph segments, timing and validity.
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
  keep only the previously published committed snapshot with its original
  timestamp; before any snapshot exists publish uninitialized/no sample.
  Publish an actual available lifecycle/fault transition promptly.
- `crates/balance-sim/src/closed_loop/trial.rs`: the existing batch API runs
  the qualified event loop to completion and traces mix observations,
  events and ground truth. GUI-02 needs a passive host-side observation seam
  at completed events, or an equivalent replay of the public sensor events
  through unchanged production code. Do not substitute truth for an absent
  snapshot. Do not use the wall clock or browser render ticks to step physics.
  Whether the seam requires an additive host simulator API is a GUI-02
  decision; headless execution and existing proof must remain unchanged.
- `InertialSample` supplies sensor-frame specific force, angular velocity
  and acquisition time; `Measurement` distinguishes unavailable reasons.
  Capture at the real acquisition boundary, not from physical state.
  A missing scheduled delivery must not cause fabricated raw data.
- Real producer: obtain the same snapshot at the completed control event
  with the same sample clock. Optional diagnostic capture must be bounded and
  nonblocking; actual embedded instrumentation/timing qualification is outside
  GUI-01. No hardware connection or motor operation is authorized here.

## 2. State v1 — one complete message, no patches

Normative structural definition: [gui-state-v1.schema.json](gui-state-v1.schema.json).
All named fields are required; nullable fields explicitly encode absence.
Unknown properties or versions are rejected (including truth, position, yaw,
world wheel speed and actuator torque). Any incompatible change requires a
new schema version and explicit compatibility handling. JSON uses UTF-8;
numbers here are finite integers, not decimal strings, NaN or Infinity.
All timestamps, sequences and counters fit the JavaScript safe integer range
(`±(2^53-1)`). No bitwise narrowing of timestamps in TypeScript.

| Field | Meaning |
| --- | --- |
| `version` | 1 |
| `stream_id` | Opaque epoch identifier, not source identity; fresh on producer reset, source switch, replay seek or reconnect |
| `sequence` | Starts at zero at epoch creation; strictly increases for each emitted frame; gaps permitted |
| `time_us` | Source monotonic time of frame capture, microseconds, in the same clock domain as nested sample times |
| `run_state` | running, paused or ended; transport lifecycle only, not estimator or robot arming state |
| `attitude` | Current estimator lifecycle and last accepted projection, always present |
| `acquisition` | Latest delivered raw acquisition in sensor axes, or null |
| `wheels` | Optional coherent pair of cumulative emitted STEP counters and geometry, or null |

### Example: an upright accepted frame without raw telemetry or wheel counters

```json
{
  "version": 1,
  "stream_id": "session_01",
  "sequence": 0,
  "time_us": 1000000,
  "run_state": "running",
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

### Acquisition mapping

Raw specific force in micro-g (1 g = 9.80665 m/s²) and angular velocity in
millidegrees/s are copied from the coherent `InertialSample` before calibration,
in sensor-frame axes, with its own `sample_time_us`. They are not corrected body
linear acceleration; specific force includes the gravity reaction. Both
measurements have status available/missing/saturated/invalid; value is a
three-component vector only for available. A late acquisition can be older
than the latest accepted snapshot. It must not be joined to it by inventing
an equal timestamp. Display these vectors separately and label sensor axes.
A real device may supply only attitude; acquisition is then null.

### Wheel mapping: optional, not measured motion

- Both wheels share `sample_time_us` for the counter capture. Each carries
  `emitted_steps` (signed cumulative STEP pulses physically emitted by its
  pulse-generation interface, not requested pulses or motor feedback),
  installed `radius_um` and configured effective `steps_per_revolution`
  (external STEP pulses per mechanical revolution including microstep/gear
  configuration, not driver interpolation). `track_width_um` is wheel-centre
  separation. All dimensions positive; actual configured geometry must be
  provided by the producer and never inferred from rendering meshes.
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
An invalid vector rejects the frame, including zero and materially nonunit
vectors. Correct hemisphere flag remains authoritative near rounding ties.

STEP preprocessing GUI-04 must document asset/hash, units, axes, axle pivot,
body/wheel separation and tessellation settings. GLB is rendering geometry
only; no automatic mass, inertia or wheel-radius identification.

## 4. Time, validity and lifecycle (normative semantic checks)

JSON Schema validates shape and local bounds; producer/consumer MUST also
check the following cross-field and temporal rules before displaying state:

- Nested timestamps must be <= time_us. Repeated accepted timestamp is
  permitted (publication is not acquisition); it must preserve the accepted
  quantities, raw/effective scores and corrected gyro. Lifecycle and
  readiness flags can change without a new sample. Within an epoch the
  frame clock and accepted timestamp cannot regress; loss of accepted data
  from an explicit estimator reset requires a new epoch. Acquisition capture
  and wheel times must not regress in their respective streams. A missing
  optional block signifies unavailable, clears its display, never substitutes
  zero. Reject duplicate/decreasing sequences, malformed frames and wrong
  versions without advancing display state; show a data error until a valid
  frame is received. On epoch change reset all history and counter baselines.
- The snapshot is source-fresh if state is valid or gyro_only, projection
  exists, and time_us - sample_time_us <= 7000. Exactly 7000 is included
  (SIM-00 nominal age bound); this is a display rule, not a control gate.
  Invalid/initializing/uninitialized never provide live pose. A fresh
  gyro_only sample is displayed distinctly as degraded (regardless of
  conditional budget), never labelled nominal. If budget is unavailable,
  show that fact; the GUI cannot authorize control. Singularity removes
  pitch/rate graphs, not a valid vector.
- UI labels stale, invalid, initializing, unavailable, degraded,
  disconnected, paused and ended distinctly. A stale/invalid/disconnected
  display may retain last drawable orientation only if visibly frozen and
  labelled historical; no fresh extrapolation. Ended and paused are
  explicitly labelled even when the last estimate was valid. A disconnected
  or transport-stale stream takes precedence over a paused cached frame.
- For optional raw measurements and counters, assess each acquisition's own
  age by the same 7000 us display threshold; do not imply simultaneous data
  when their times differ. Gaps and unavailable statuses are not zero
  samples. Graph x axis uses source timestamps; repeated sample times are
  not extra independent samples. Graph gaps are not interpolated across
  invalidity, absence, reset or source switches.
- Use receiver monotonic arrival time independently of source time:
  >500 ms without a valid frame marks transport-stale; closed socket marks
  disconnected immediately. Paused/ended heartbeat frames maintain the
  link, not sample freshness; source-clock age stops progressing while a
  simulated source is paused. Replay uses recorded source times, not
  browser time. Browser background-tab pauses require freshness recheck on
  resume, never catch-up integration or estimated motion.
- Default rendering target 60 fps, no dependence on rendering cadence.
  During simulation the qualified 416 Hz scheduler and its exact event
  calendar remain unchanged. The producer emits a bounded latest snapshot
  on a host-side cadence targeting 60 messages/s (not >416 Hz nominal);
  publish lifecycle/fault transitions and terminal state promptly. During
  pause/end send heartbeat frames at least every 250 ms, retaining source
  time and prior accepted sample. A live real source must continue advancing
  time even if no IMU samples arrive. Coalescing is allowed for visual
  traffic; report sequence gaps, which indicate skipped frames after sequence
  assignment, not all skipped acquisitions. Do not claim lossless acquisition.
  Independent numerical proof remains in original headless traces.

## 5. Transport and operation boundaries

- Rust host serves the bundled browser application; same-origin HTTP and
  read-only WebSocket endpoint `/api/v1/state`. One UTF-8 JSON object
  per text message, <=16 KiB, validate on both ends; reject binary messages,
  incompatible version and unexpected application messages. No client
  command is accepted on the state socket. Use bounded latest-state queues
  per observer and close slow clients instead of blocking the producer.
  One active source at a time; each connection has a fresh epoch and full
  initial frame, no reliance on cached state. If multiple clients observe
  the same producer, their stream epochs/sequences may differ; sample values
  and timestamps must not.
- Localhost by default, no public exposure. Tablet/phone access through
  explicitly configured host networking; non-loopback serving requires
  authenticated access, HTTPS/WSS and strict origin checks before enabling,
  not an implicit LAN bind. GUI-02 must implement/validate the deployment
  policy or remain loopback-only.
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
  plus separate session provenance metadata (source kind, software SHA,
  config/geometry identity where available). Web display capture is not
  a lossless raw trace. Replay validates original ordering, keeps recorded
  sample times, uses a new transport epoch on seek/reconnect, and uses the
  same renderer. No replay into real hardware or control inputs.

## 6. Roadmap after GUI-01

| Stage | Deliverable |
| --- | --- |
| GUI-02 | Rust host, bounded producer adapters and read-only WebSocket |
| GUI-03 | TypeScript browser foundations and common state decoder/validity |
| GUI-04 | STEP-to-GLB conversion and verified model axes |
| GUI-05 | Attitude-only animation using common state |
| GUI-06 | IMU/counter display and separately reviewed motion estimation |
| GUI-07 | Charts, diagnostic display, recording and replay |
| GUI-08 | Simulator-only scenario operations |
| GUI-09 | Independent final qualification |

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

Later runtime stages must test the actual source adapters, semantic checks,
source parity, delayed and malformed frames, slow observers, replay,
geometry and stop/fault handling. Test and qualify non-interference against
SIM-00; GUI-01 does not establish those runtime properties.

## Responsibilities and retained limitations

ChatGPT develops and runs ordinary development tests; Claude performs
independent qualification on Lionel's local environment; Lionel alone
accepts and merges. No mutation/search/validation/qualification campaigns
in CI; only normal lint, build and test jobs. No changes to CI in GUI-01.
O-17, O-18, m-2, m-3, m-4 and m-11 stay open as tracked in SIM-10. Preserve
F6 narrow margin, synthetic damping, passive-effect sensitivity and no
station keeping. Transfer to real robot remains unqualified. No neuronal
supervisor implementation, physical operation or merge in GUI-01.
