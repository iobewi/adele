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

The preview rejects invalid input, inhibited or non-running states,
unavailable wheels, non-valid/unready attitude, noncoincident or stale
samples, inverted/nonplanar poses and gaps. Provisional preview domain:
age <= 7000 us, interval <= 100 ms, absolute pitch <= 30 degrees,
lateral up component <= sin(1 degree), absolute turn per interval <=
90 degrees. These restrict this experimental estimator only, not the
v1 acceptance contract or control. Identical repeated samples produce no
new estimate; a changed repeat resets the segment. Unavailability and
epoch changes clear the segment; gaps are not interpolated. The next
eligible observation becomes a fresh zero baseline. Tests exercise exact
signed counter deltas, reversal, pitch correction, configured geometry,
turns, gyro projection, gaps and parity of sources.

## Proposed v2 integration — approval required

The frozen design requires a separately approved schema version for
estimated motion. This is a proposal, **not an active protocol**. Before
GUI-06b, agree on the following representation and independently review
the preview:

- A v2 frame would preserve the entire v1 observation envelope and
  semantics, change its version to 2, and add exactly one required
  `motion` object. A separate closed schema and explicitly versioned
  read-only stream are needed; v1 must continue unchanged. No producer
  may send v2 to a v1 receiver. Negotiation/versioning and replay behavior
  must be specified and tested before activation.
- The object is a discriminated union: `unavailable` (explicit reason,
  no numeric estimate), `baseline` (origin and sample timestamp only),
  `no_new_sample` (no estimate), or `conditional` (fields below).
  Unavailable reasons correspond to the preview's explicit failure
  categories, including stale, missing or asynchronous input. No silent
  fallback, fabricated zero speed or reuse of last coordinates as fresh.
- Conditional payload candidate, using canonical safe integers and
  explicit units; timestamps are source microseconds:

| Field | Meaning |
| --- | --- |
| origin_sample_us, previous_sample_us, sample_us | Segment origin and interval endpoints; strictly ordered endpoints |
| left_arc_um, right_arc_um | Interval relative-to-ground arcs *under rolling assumptions* |
| forward_um_s | Conditional mean forward speed |
| wheel_yaw_mdeg_s, gyro_up_mdeg_s, yaw_disagreement_mdeg_s | Wheel-derived rate, projected gyro and difference |
| x_um, y_um, relative_heading_mdeg | Local segment coordinates, arbitrary initial heading |
| provenance | Constant `conditional_step_attitude` |
| uncertainty | Constant `unbounded` (no defensible finite bound) |

  Conversion must reject values outside signed safe-integer range or
  non-finite quantities; no wrap or saturation masquerading as valid.
  Receiver must validate temporal and segment consistency and inherit
  the existing transport/source freshness gates. Historical estimates
  must be explicitly labelled; no browser-side integration or correction.
  No absolute heading, measured speed, global pose, or measured
  wheel rotation is implied. No new fields may leak simulation truth.
- Any position visualization or relative yaw animation needs a separate
  review of these semantics. Until then retain the qualified tilt-only
  3D rendering. Use the same producer-side computation for real,
  simulated and replay observations, never a simulation-only motion
  truth API. If the observations are absent, motion is unavailable.
- The evidence required before extending the model beyond conditional
  odometry includes synchronized actual STEP capture, calibration,
  missed-step/slip characterization and independent ground reference.
  A gyro alone is insufficient to identify absolute position or speed.

No GUI-07 work, hardware operation, gain change, new CI qualification
campaign or merge is part of this candidate.
