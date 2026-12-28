# GUI-06a — IMU and wheel observations, conditional odometry preview

## Qualified reference

GUI-05-R1 (`b1aac60d7e0db0800a992fb7a37360e92c424eb5`) received
an independent PASS on all ten controls, including the reference desktop
performance measurement. Lionel authorized closure and the next milestone.
GUI-05 O-1, O-2 and O-3, POC O-1 and O-3, and GUI-03 O-2 are closed.
The measured refresh rate was display-limited; native Windows compilation
remains unverified. Other historical observations remain tracked.

## Scope of this candidate

- Expose the already available v1 specific force (g), angular velocity
  (degrees/s), signed emitted STEP counts, configured wheel radii,
  external STEP/revolution and configured wheel track in the existing UI.
  Optional blocks retain their independent Current/Historical/Unusable/
  Unavailable status; suppress unusable or absent values. Existing charts
  and tilt rendering are unchanged.
- No simulated truth, no invented counter, no assumption that a motor
  followed the STEP pulses. F1/F6 still have no independent wheel block.
  Geometry comes only from the producer, never the GLB.
- Add a host-only, **unconnected** Rust motion preview to test conditional
  planar odometry before approving any wire extension. No production path
  calls it; no browser integration or motion/control command is added.
  The qualified v1 schema, host producer, simulator and embedded crates
  remain unchanged.

## Conditional calculation

Use successive coherent accepted attitude and wheel samples at exactly
the same source timestamp. For each side, with signed emitted counter
increment n, configured mechanical radius r and external pulses N:

    arc_i = r_i * (2*pi*n_i/N_i + delta_pitch)
    distance = (arc_left + arc_right)/2
    delta_heading = (arc_right - arc_left)/track
    mean_forward_speed = distance/dt
    mean_wheel_yaw_rate = delta_heading/dt

The chassis pitch correction follows the frozen design (SIM-00:
psi = phi + theta). The gyro projection on world up is the mean of the
endpoint dot products of the corrected body gyro and estimated up vector.
The difference from wheel-derived yaw rate is diagnostic, not a calibrated
slip detector or a fusion correction.

The local displacement increment uses constant curvature, with heading
zero at each segment's first accepted sample. Positive heading turns
left; local x is initially forward and y initially left. This approximation
requires planar rolling, no missed steps and valid installed dimensions.
The heading is relative and unwrapped, not a compass heading. Slip,
configuration error and drift are unobservable in general; no finite
uncertainty bound is claimed. Neither a small gyro disagreement nor a
valid tilt proves rolling without slip.

The preview rejects invalid input, any non-armed or non-running state,
unavailable wheels, non-valid/unready attitude, noncoincident or stale
samples, inverted/nonplanar poses and gaps. Provisional preview domain:
age <= 7000 us, interval <= 100 ms, absolute pitch <= 30 degrees,
lateral up component <= sin(1 degree), absolute turn per interval <=
90 degrees. These restrict this experimental estimator only, not the
v1 acceptance contract or control. Identical repeated samples produce no
new estimate; a changed repeat resets the segment. Unavailability and
epoch changes clear the segment; gaps are not interpolated. The R1
preview requires explicit nonzero maximum STEP emission rates per wheel
(no default). These are producer configuration, not PID demand. Reject
either absolute signed counter delta greater than
`ceil(max_steps_per_s * dt_us / 1_000_000)` using exact integer
arithmetic. The ceiling admits unknown pulse phase for nonintegral
intervals. The configured rate must bound actual STEP spacing, including
any burst behavior; a rate average is not sufficient. This detects
implausible jumps (including the reported simultaneous counter reset),
not every possible reset or missing step. The signed net increment cannot
detect excessive total pulse activity when opposite directions cancel.
A reset or rate/geometry change
requires a new epoch even when its numerical delta is small. The next
eligible observation becomes a fresh zero baseline. Tests exercise exact
signed counter deltas, reversal, pitch correction, configured geometry,
turns, gyro projection, gaps and parity of sources.

## GUI-06a-R1 — focused response to independent review

Independent GUI-06a qualification on
`b3d98924783669fbccd054a4c18ce77630d32b84` returned PASS on all twelve
controls (Q08 and Q10 with reservations), 361 Rust tests in debug and
release, 24 TypeScript, 10 Python and green CI. The reviewer compared
9,240 intervals and 13 trajectories. This is prototype evidence; it
does not approve a wire extension.

- O-1: require explicitly armed operation; disarmed, unknown, inhibited
  and paused states clear the current segment. A fresh baseline is
  required when estimation resumes.
- O-2: per-side configured rate ceiling rejects impossible signed STEP
  deltas before any arc, velocity or heading is computed.
- O-3: retain the original arithmetic and add directed tests of
  disarm/unknown/pause, rate boundaries in both directions, common
  counter reset, large counters, roll and inversion, and accumulated
  heading beyond a complete turn.

Only the unpublished preview, its tests and documentation change.
No transport, browser, physical model, embedded crate, GLB or CI change.
The prototype still accepts exactly coincident source samples; the
asynchronous pair rule below is proposed for GUI-06b, not silently
activated in v1.

## Proposed v2 integration — R1 draft, approval required

The frozen design requires a separately approved schema version for
estimated motion. This is a proposal, **not an active protocol**. The
summary supplied by the independent reviewer mentions nine requested
amendments but details only three. This draft addresses those three
and the known O-1/O-2/O-3 findings. The remaining six require the full
review report before the proposal can be called complete.

### 1. Counter availability and configuration

- First operational source: SIM-00's actual emitted STEP events, through
  an additive passive observation boundary; capture signed, cumulative
  counters for both sides on their shared source clock. Do not derive
  counts from requested/executed rate, rotor position, physical position,
  or integrate a nominal frequency. No reconfiguration of physical
  parameters or gains. SIM-00 regression must be shown before using
  the new boundary. If the fixture cannot provide both trustworthy
  counters, the wheel and motion blocks remain unavailable.
- Use synthetic v1/v2 fixtures only for tests. The future real producer
  must expose exactly the same data/semantics, independently of the
  actual motor following the steps. Do not fake real data.
- The configured per-side maximum STEP emission rate must come from the
  pulse-generation configuration. It is an upper bound on the number
  of actual pulses, accounting for instantaneous spacing, not a rate
  command. Proposed v2 adds per-side positive safe integer
  `max_steps_per_s` to the motion configuration, alongside the paired
  wheel geometry of v1. The producer owns this configuration, immutable
  within an epoch. If missing, motion is unavailable. Reset, overflow,
  microstep/geometry or limit change forces a new epoch; numerical
  threshold checks alone cannot detect small counter resets.

### 2. Latest committed state, not delta-only events

A separate v2 read-only stream would preserve v1 fields and semantics,
change the version to 2, and add exactly one required `motion` object.
Keep v1 unchanged and never send v2 to a v1 receiver. A closed schema,
explicit versioned endpoints, compatibility and source/replay semantics
must be implemented and independently reviewed before activation.

A motion object is a self-contained snapshot of the latest committed
estimator state, not an update to be integrated by the browser:

- `unavailable`: explicit reason and no numeric estimate; invalidates
  the current segment, optionally retain a historical view locally
  with its original timestamp and segment identity.
- `baseline`: origin and paired timestamps, no inferred speed or
  displacement; identifies a fresh local segment.
- `conditional`: complete payload below, including accumulated
  coordinates and original interval timestamps. A heartbeat or ordinary
  publication with no new coherent pair repeats that full committed
  payload and never moves its timestamps. There is no wire
  `no_new_sample` status that would erase the latest result.

Each new segment has an epoch-local monotonically increasing safe-integer
`segment_id` allocated by the producer (not merely a timestamp, which can
repeat on a reset). Overflow requires a new epoch. Each conditional
snapshot includes its interval and segment identity, so a client
joining late or missing updates can recover current coordinates without
reconstructing missed increments. Epoch/segment changes cut trajectories.
Source/publication liveness alone does not make retained motion fresh:
check original pair times against current source time and existing
transport/progress gates; a repeated estimate never extends its own
freshness. Mark it historical if either current sample's age exceeds the
approved freshness limit (initial proposal: 7 ms for the latest pair)
or source/transport is no longer live. No fabricated zero, interpolation
or client-side correction. Unavailable has priority over cached results.

### 3. Coherent capture without exact microsecond equality

Do not rewrite the capture times. Wheel counters share one actual
capture timestamp, and the estimator supplies its own accepted IMU time.
Both belong to the same monotonic source clock. A future producer
selects a coherent pair using a documented finite `max_pair_skew_us`
(initial proposal: 1,000 us, to be approved and characterized against
the real 416 Hz capture schedule). Both measurements must be nonfuture,
at most 7,000 us old at pair commitment and within that configured skew.
Reject out-of-order, changed repeated or expired observations. Both
timestamps must strictly progress before a new pair is integrated;
an unchanged member is not a new estimate. The producer may wait for a
coherent pair, but stale, missing, invalid or out-of-domain observations
must invalidate the current segment rather than bridge a gap. Each
pair's interval in either clock timeline must be no more than 100 ms.

Use the actual wheel-capture interval for STEP rate and forward speed;
the pitch/gyro observations are from their explicitly distinguished IMU
times. Using nearby (rather than identical) times introduces additional
approximation, which is not quantified by the present preview.
No interpolation or extrapolation of missing samples is proposed.
The maximum skew is a coherence gate, not a guarantee of accuracy.
The numeric result remains conditional with unbounded uncertainty.
Implementation, tests for skew boundaries and independent review are
required in GUI-06b before use.

### 4. Proposed payload

All numbers on the wire are canonical safe integers. Times below are
source microseconds, not publication time; paired timestamps are
carried separately.

| Field | Meaning |
| --- | --- |
| segment_id | Monotonic segment identity within epoch |
| origin_wheel_us, origin_attitude_us | First coherent pair in segment |
| previous_wheel_us, previous_attitude_us | Previous pair |
| sample_wheel_us, sample_attitude_us | Latest pair |
| left_arc_um, right_arc_um | Interval arcs under rolling assumptions |
| forward_um_s | Conditional mean forward speed |
| wheel_yaw_mdeg_s, gyro_up_mdeg_s, yaw_disagreement_mdeg_s | Wheel-derived rate, projected gyro and difference |
| x_um, y_um, relative_heading_mdeg | Local segment coordinates, arbitrary initial heading; heading unwrapped |
| provenance | Constant `conditional_step_attitude` |
| uncertainty | Constant `unbounded` |

For each sensor timeline, origin <= previous < sample <= current
source time. Validate skew at both endpoints, configuration and
interval limits, consistency of segment and repeated snapshot,
and semantic availability; reject nonfinite results or output beyond
safe integer representation before serialization. No clamp, silent
wrap or extrapolation as fresh. Without trustworthy simultaneous
counter capture or a valid calibrated attitude, the claimed motion
estimate is unavailable.

Any position visualization or relative yaw animation needs review
of these semantics. Until then retain the qualified tilt-only 3D
rendering. Same producer-side computation for real, simulated and
replay observations; no physical simulation truth in the common
channel. Real uncertainty remains unbounded: no absolute heading,
measured speed, global pose or measured wheel rotation is implied.
A small wheel/gyro disagreement is not a slip detector.

No GUI-06b/GUI-07 work, hardware operation, gain change, new CI
qualification campaign or merge is part of this candidate. This
draft does not activate or approve v2.
