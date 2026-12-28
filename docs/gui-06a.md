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

## Independent R1 result and deferred observations

The independent requalification of `62311164e1f664e9945b0417c7d19df345bf0600`
returned PASS for code: 366 Rust tests in debug and release, 24 TypeScript,
10 Python, four green CI jobs. O-1 and O-2 are closed; O-3 is partly covered
and nonblocking. The v2 proposal still required completion.

Before connecting the preview in GUI-06b:

- R1-O1: add targeted checks of y and heading reset, epoch changes
  mid-segment, cumulative y, off-axis and endpoint-averaged gyro,
  asymmetric pulses/revolution, left/right arc ordering, and wide
  integer multiplication.
- R1-O2: actual counter reset must always create a new epoch, including
  small resets below the rate ceiling; test this at the producer.
- R1-O3: floor-to-microsecond timestamps can reject a legitimate STEP
  at the exact rate ceiling. Proposed GUI-06b correction: use
  `ceil(rate * (dt_us + 1) / 1_000_000)` for the bound only, in wide
  integer arithmetic; retain actual measured dt for motion and the
  existing interval limits. The additional microsecond covers capture
  timestamp quantization, not arbitrary scheduling jitter. Test the
  ceiling and the first impossible count; the R1 executable is unchanged.

O-4 (negative zero in readout) remains optional. No further executable
qualification is implied by the document-only revision below.

## Proposed v2 integration — complete review draft, approval required

The frozen design requires a separately approved schema version for
estimated motion. This is a proposal, **not an active protocol**. This
document incorporates the full independent report's V-1 through V-11
proposals. It is submitted for documentary review and Lionel's explicit
approval; neither a schema nor production protocol has been activated.

### 1. Counter availability and configuration

- Proposed first operational source, subject to Lionel's explicit approval:
  SIM-00's actual emitted STEP events, through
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
  command. For v2 the mandatory `motion.max_steps_per_s` field is
  either null (configuration missing) or exactly an object with positive
  safe-integer `left` and `right` rates in STEP/s. No default. The
  v1 wheel block stays byte-for-byte identical in schema. The producer
  owns the rate configuration, immutable within an epoch, including
  transition between missing and known. If missing, motion is unavailable.
  Reset, overflow,
  microstep/geometry or limit change forces a new epoch; numerical
  threshold checks alone cannot detect small counter resets.

### 2. Latest committed state, not delta-only events

A separate v2 read-only stream would preserve v1 fields and semantics,
change the version to 2, and add exactly one required `motion` object.
Keep v1 unchanged and never send v2 to a v1 receiver. The v2 endpoint
is `/api/v2/state`, requiring WebSocket subprotocol `adele-timed-v2`.
A v2 client must request and verify that exact subprotocol; reject
upgrades without it and never silently fall back to v1. The legacy
`/api/v1/state` and `adele-timed-v1` behavior are unchanged. The v2
timed envelope has exactly `transport_version: 2`, `clock_id`,
`published_us`, and `state` (the complete v2 state); reuse the same
host clock and read-only `/api/v1/clock` endpoint. Preserve the GUI-03
timing, lexical, size (16 KiB state, 16 KiB + 512 bytes envelope),
origin, read-only and reconnect rules, including the original cached
publication stamp. Measure richer v2 frame throughput against the
unchanged GUI-03 reference conditions. A closed schema and these
transport rules must be implemented and independently reviewed before
activation.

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

Each new segment has an epoch-local strictly increasing nonnegative
safe-integer `segment_id` (first segment 0) allocated by the producer (not merely a timestamp, which can
repeat on a reset). Overflow requires a new epoch. Each conditional
snapshot includes its interval and segment identity, so a client
joining late or missing updates can recover current coordinates without
reconstructing missed increments. Epoch/segment changes cut trajectories.
Source/publication liveness alone does not make retained motion fresh:
check original pair times against current source time and existing
transport/progress gates; a repeated estimate never extends its own
freshness. Mark it historical if either current sample's age exceeds the
approved freshness limit (initial proposal: 7 ms for the latest pair)
or source/transport is no longer live. Age alone does not invalidate
the retained motion object; the 100 ms no-commitment rule in section 4
bounds the wait for a new pair. No fabricated zero, interpolation or
client-side correction. Unavailable has priority over cached results.

### 3. Coherent capture without exact microsecond equality

Do not rewrite the capture times. Wheel counters share one actual
capture timestamp, and the estimator supplies its own accepted IMU time.
Both belong to the same monotonic source clock. A future producer
selects a coherent pair using a documented finite `max_pair_skew_us`
(initial proposal: 1,000 us, to be approved and characterized against
the real 416 Hz capture schedule). Both measurements must be nonfuture,
at most 7,000 us old at pair commitment and within that configured skew.
Reject out-of-order and changed repeated observations. Both timestamps
must strictly progress beyond the committed pair before a new pair is
integrated; an unchanged member is not a new estimate. The skew and
sample-age limits apply to candidate pairs, not to an intermediate
event with only one advancing member or an already committed pair.
Section 4 defines immediate invalidation and the maximum wait.
Each pair's interval in either clock timeline must be no more than
100 ms. Capture counters at the IMU event where possible, retaining
their actual times, and select the newest coherent committed pair
before each publication without changing the qualified event calendar
or inventing data.

Use the actual immediate wheel-capture interval for STEP admission and
pose integration. For published rates use the trailing source-time
window defined in section 4 (GUI-06b-R1). The pitch/gyro observations
are from their explicitly distinguished IMU times. Using nearby (rather than identical) times introduces additional
approximation, which is not quantified by the present preview.
No interpolation or extrapolation of missing samples is proposed.
The maximum skew is a coherence gate, not a guarantee of accuracy.
The independent reviewer measured up to 0.02 mm position and 1.7 mm/s
velocity differences at 1 ms skew in three SIM-00 trials (pitch rate
up to 17 degrees/s). This is exploratory evidence, not a bound for
other dynamics or real hardware. The numeric result remains conditional
with unbounded uncertainty.
Implementation, tests for skew boundaries and independent review are
required in GUI-06b before use.

### 4. Exact motion payload (V-5 to V-11)

The v2 state differs from v1 only in version and the required
`motion` object. All objects below are closed (no extra properties);
all listed fields are required for their particular variant. No implicit
nulls, omitted required fields, or numeric zero as a missing estimate.

| Variant (`status`) | Exact field set |
| --- | --- |
| `unavailable` | status, reason, segment_id, max_steps_per_s |
| `baseline` | status, segment_id, max_steps_per_s, origin_wheel_us, origin_attitude_us |
| `conditional` | status, segment_id, max_steps_per_s, origin_wheel_us, origin_attitude_us, previous_wheel_us, previous_attitude_us, sample_wheel_us, sample_attitude_us, rate_start_wheel_us, rate_start_attitude_us, left_arc_um, right_arc_um, forward_um_s, wheel_yaw_mdeg_s, gyro_up_mdeg_s, x_um, y_um, relative_heading_mdeg, provenance, uncertainty |

`segment_id` is null only for unavailable (no active segment), otherwise
a nonnegative safe integer. `max_steps_per_s` is the configuration
object defined in section 1 or null, and must be nonnull for baseline and
conditional. An unavailable snapshot may retain the known configuration
but no coordinates or sample times. Baseline has only the origin pair,
which is also its current pair, and no inferred zero velocity. Both
baseline and conditional require valid paired observations, an armed,
running source and known configuration. Repeated snapshots of the same
committed estimate retain exactly the same motion object until a new
pair, invalidation, or segment change; no numerical updates from the
browser.

| Field | Type and meaning |
| --- | --- |
| status | Exact variant string above |
| reason | Closed string enum below; unavailable only |
| segment_id | Nonnegative safe integer or null as above |
| max_steps_per_s | null or closed object: left/right positive safe integers, STEP/s |
| origin_wheel_us, origin_attitude_us | Nonnegative safe integer source times, first coherent pair |
| previous_wheel_us, previous_attitude_us | Nonnegative safe integer source times, previous pair |
| sample_wheel_us, sample_attitude_us | Nonnegative safe integer source times, latest pair |
| rate_start_wheel_us, rate_start_attitude_us | Nonnegative safe integer source times, first pair of rate window |
| left_arc_um, right_arc_um | Signed safe integers, immediate interval arcs under rolling assumptions |
| forward_um_s | Signed safe integer, conditional mean longitudinal speed over the rate window |
| wheel_yaw_mdeg_s, gyro_up_mdeg_s | Signed safe integers, wheel-derived yaw rate over the rate window and mean of its endpoint gyro projections |
| x_um, y_um | Signed safe integers, displacement of the **midpoint of the wheel axle projected onto the local ground plane**, not COM or IMU |
| relative_heading_mdeg | Signed safe integer, unwrapped relative heading |
| provenance | Constant `conditional_step_attitude` |
| uncertainty | Constant `unbounded` |

Local coordinates start at the axle-midpoint projection at the segment's
first coherent pair, x forward, y left, zero heading, positive turns left.
Do not rotate/translate a rendered robot about the IMU or COM in place
of this point; unequal configured wheel radii retain the planar
approximation, not a new 3D contact model.

#### GUI-06b-R1 — trailing rate window (O-1)

Approved by Lionel before GUI-07 recording. Keep every accepted pair and
integrate its immediate interval exactly as before. Do not subsample the
pose, alter STEP admission, change D-1, or use publication/host time.

For current pair (w, a), select the newest committed pair (rw, ra) in
the same segment with rw <= w - 16,667 us, or the origin if no such
pair exists (shorter window during warm-up). Report rw and ra as
`rate_start_wheel_us` and `rate_start_attitude_us`. No interpolation;
after warm-up the window spans at least 16,667 us and can be longer
for irregular arrivals (at most 116,666 us given the 100 ms pair gate).
No history survives a segment reset, rejection or epoch change.
Repeated/intermediate events retain the complete previous snapshot,
including the rate-start timestamps.

Compute each rate-window arc with the exact signed counter delta and
endpoint pitch difference using that wheel's geometry, as for the
immediate interval. Divide their mean by (w-rw) in seconds for forward
speed, and their difference (right minus left) divided by track and
duration for wheel yaw rate. The gyro diagnostic is the arithmetic
mean of the world-up gyro projections of those same endpoint pairs;
it is not a continuous gyro integration. Pose, immediate interval arcs
and previous-pair timestamps retain their existing meaning. The sender
must not smooth across a break or use absolute physical truth.
The schema requires both rate-start timestamps for conditional motion;
baseline and unavailable are unaffected. At the receiver, validate
both times as a coherent pair between origin and previous pair
(inclusive), with matching endpoint identity, window duration no
greater than 116,666 us and a shorter-than-target window only from the
origin. Retained snapshots follow the unchanged freshness gates.
This changes v2 before independent qualification and any v2 recording;
the v1 contract and schema remain unchanged.

#### Resolution and rounding

The wire resolution is 1 micrometre, 1 micrometre/s, 1 millidegree or
1 millidegree/s as applicable, and 1 microsecond for timestamps. This
is representation resolution, **not measurement accuracy**. With the
configured radius r and N external STEP/revolution, one count corresponds
to 2*pi*r/N of arc. At 50 mm, 3,200 STEP/rev and 250 mm track, one
additional STEP on one side over a 16,667 us rate window produces approximately 2.9 mm/s
of forward-speed increment and 1.35 degrees/s of wheel yaw increment,
even in perfectly rolling motion. The pitch correction and skew add
their own effects. This floor depends on geometry, timing and side;
the GUI must not infer slip or raise an alert from an isolated
wheel/gyro disagreement. Report this quantization limitation in the
motion diagnostic view.

Convert each finite unrounded result independently to its defined unit
and round to nearest integer, ties **away from zero**, for both signs.
Reject nonfinite or rounded out-of-safe-integer-range results before
integer conversion; no saturation, wrapping, negative zero or
rounding feedback into the integrated state. Timestamp quantization
remains the producer's actual floor-to-microsecond convention (not
this numerical rounding rule). The rate ceiling quantization correction
in R1-O3 applies only to STEP admission. Omit
`yaw_disagreement_mdeg_s` from the wire: a viewer may display
`wheel_yaw_mdeg_s - gyro_up_mdeg_s` from the two published rates
using exact integer subtraction (or suppress if outside safe range).
This derived display can differ by up to 1 mdeg/s from rounding the
unrounded difference; diagnostic only, never feedback or fusion.

#### Closed reasons and precedence

Evaluate the following top-to-bottom at the producer, considering only
conditions applicable to the current event under the pairing rules below;
first applicable reason wins. Invalidate the active segment upon an
unavailable result. The next eligible pair starts a new baseline; never
integrate across the interruption.

| Priority | reason | Condition |
| --- | --- | --- |
| 1 | not_running | Paused or ended |
| 2 | inhibited | Inhibited operation |
| 3 | not_armed | Any other non-armed operation |
| 4 | wheels_unavailable | Required wheel observation absent/unusable, including invalid ordering/future capture or geometry suspension; age alone is not unavailability while waiting for a pair |
| 5 | attitude_unavailable | Required accepted calibrated attitude absent, invalid/unready or unusable |
| 6 | configuration_missing | Required motion rate configuration absent |
| 7 | skew_exceeded | Absolute pair skew greater than 1,000 us |
| 8 | stale | Either pair sample older than 7,000 us |
| 9 | non_planar | Inverted, pitch beyond 30 degrees, lateral up component beyond sin(1 degree), or unavailable planar projection |
| 10 | changed_repeated_sample | Previously observed data changed at unchanged sample time |
| 11 | gap | Either candidate-pair interval exceeds 100,000 us, accepted pair chronology cannot advance without a discontinuity, or source time advances more than 100,000 us beyond either timestamp of the last committed pair without a new commitment |
| 12 | step_rate_exceeded | Either signed net increment exceeds its configured ceiling (see R1-O3) |
| 13 | outside_domain | Turn exceeds 90 degrees per pair interval, or result cannot be represented safely |

A genuinely repeated unchanged pair is not an error and does not
recompute or refresh the result. Conditions 1-6, 9 and 10 are evaluated
on every accepted source event; "unusable" in conditions 4-5 does not
include mere age of an otherwise valid retained member. Conditions 7,
8 and 11-13 (except the no-commitment deadline in 11) are evaluated
only on a candidate pair, i.e. when both members are strictly newer
than the committed pair (or on the first pair of a segment). Until such
a pair exists, retain the committed motion object unchanged; its age
alone does not invalidate it, and it becomes historical at the
receiver under the 7,000 us rule. If source time advances more than
100,000 us beyond either timestamp of the committed pair without a
new commitment, publish unavailable/gap, respecting higher-priority
applicable reasons. A candidate pair violating conditions 7, 8 or
11-13 invalidates the segment immediately. Check the no-commitment
deadline on every accepted event before committing another pair;
100,000 us inclusive is allowed. Track changed repeats even before
pair commitment.

D-1 regression cases for GUI-06b: with a committed pair offset by
200 us, a subsequent lone IMU event 2,404 us later must retain the
segment, not raise skew_exceeded; a genuine two-new-member candidate
outside the 1,000 us skew limit must be rejected. Holding a committed
pair past 7,000 us makes it historical, not unavailable; at 100,001 us
without a new commitment it becomes unavailable/gap, with no reset at
100,000 us. Immediate inhibition, invalid data and changed repeats
remain invalidating at intermediate events. No worker timing or host
clock is used as source time. A structurally or core-semantically
rejected input frame is **never published** as an accepted v2 frame:
`RejectedFrame` is internal, not in the wire reason enum. Apply the
existing rejected-frame/data_error handling and do not bridge the
interrupted segment. An accepted core with unusable optional data
is published with the appropriate motion unavailability. Unknown reasons,
extra fields, incompatible field combinations, noncanonical numbers,
and unsafe integers are invalid. No automatic rearm.

For each sensor timeline, origin <= previous < sample <= current
source time. Validate skew at origin and both interval endpoints,
segment identity, configuration, interval limits and consistency of
repeated snapshots. At commitment every current-pair age is <= 7,000 us;
later retained snapshots keep those times and become historical if
either age exceeds the gate. The receiver separately enforces all
GUI-03 freshness and progress gates. Validate numeric range and
domain before serialization; no interpolation across gaps, no
position extrapolation, no display-derived motion used for control.

### 5. Recording and playback (GUI-07 boundary)

A versioned recording stores the complete validated source state,
including recorded v2 motion snapshots with their original pair
timestamps and segment identity, plus the version/provenance
in the recording manifest. An archive v1 stays v1; do not upgrade,
fabricate a motion block or silently fall back. Playback uses the
matching versioned endpoint/subprotocol. On v2 playback use the
recorded estimates verbatim, not a recalculation from recorded STEP
or attitude. Replay assigns a fresh stream epoch on source switch,
seek/loop or recorded epoch change according to the existing replay
contract; recorded segment ids remain local to the corresponding
replay epoch. Preserve recorded source/pair times and motion numbers
and generate new host publication stamps, not recorded host stamps.
The normal replay source_kind, sequence and lifecycle wrapper still
applies. Pause/end/EOF overrides must not assert live motion: publish
unavailable/not_running with null segment_id and known recorded rate
configuration; an observer may retain the prior estimate as dated
historical only. This does not alter the archive. Resume restores
recorded motion on actual recorded progress (no integration over the
pause), preserving its recorded segment identity within that replay
epoch. This is a replay presentation transition, not a new estimator
segment. A receiver must cut plotted lines across unavailable states
even if a recorded segment id later resumes. Do not construct a fresh
estimate at a fabricated timestamp. Reconnect receives the current
complete recorded snapshot subject to the normal progress gates.
GUI-07 will implement and test the recording, lifecycle and playback
details; this document does not start GUI-07.

### 6. Review and implementation gates

Any position visualization or relative yaw animation needs review
of these semantics. Until then retain the qualified tilt-only 3D
rendering. Same producer-side computation for real and simulated
observations; replay presents recorded observations and committed
estimates. No physical simulation truth in the common channel. Real
uncertainty remains unbounded: no absolute heading, measured speed,
global pose or measured wheel rotation is implied. A small wheel/gyro
disagreement is not a slip detector.

The independent documentary review of
`d94d1912216c23f29d723e89c667d701a84dd074` found V-1 through V-11
addressed, with D-1 (intermediate event versus new pair) remaining.
Sections 2-4 now incorporate the reviewer's correction, including the
100 ms no-commitment deadline. Verify D-1 with the targeted tests
during GUI-06b; no separate executable requalification is required
for this document-only change. Explicit approval of the SIM-00
counter source and corrected v2 contract by Lionel remains necessary. No GUI-06b/GUI-07 work, hardware
operation, gain change, new CI qualification campaign or merge is part
of this document-only candidate. The qualified code on
`62311164e1f664e9945b0417c7d19df345bf0600` remains unchanged.

## Maintainer decision — 2026-12-28

GUI-06a-R1 is accepted and closed at `62311164e1f664e9945b0417c7d19df345bf0600`.
The maintainer approved V-1 through V-11 with D-1, passive SIM-00
STEP observation, and development of GUI-06b. This is approval of the
contract, not independent qualification of its implementation.
R1-O1 through R1-O3 are tracked in GUI-06b.
