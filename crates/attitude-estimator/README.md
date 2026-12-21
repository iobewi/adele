# attitude-estimator

Hardware-independent integer inertial measurement and reduced-attitude building
blocks. ATT-02 implements sample representation and mounting; ATT-03 adds known
calibration and initial gyro offset estimation. No attitude estimate,
prediction, fusion or validity for motor operation is provided yet. See
[ATT design](../../docs/attitude-design.md).

- Source specific force: three signed micro-g components, each within +/-16g.
- Source angular velocity: three signed millidegrees/s components, each within
  +/-2000 deg/s. Corrected vector-norm limits are a later stage.
- Source samples use a caller-provided monotonic microsecond timestamp and
  explicit independent accel/gyro acquisition status. Saturated, missing or
  invalid observations carry no numeric payload.
- Sensor-axis calibration (ATT-03) precedes mounting. Body coordinates:
  X forward, Y left, Z up at nominal upright; only proper signed permutations
  are valid. The same transform is used for specific force and gyro.
- An optional acceleration hint describes linear acceleration at the IMU
  point in the **body** frame, excluding gravity. A lever arm represents
  displacement from a caller-selected reference point to the IMU, not an
  additional correction applied to an already IMU-point hint.
- Hint time must match the sample time. Structural validity is not authorization
  for fusion; command-derived acceleration is not measured acceleration.
- SampleTime permits checked differences only. Timing, calibration and source
  rejection policies are deferred to their respective stages.

```rust
use attitude_estimator::{
    AccelerationAid, AngularVelocity, InertialSample, Measurement, Mounting,
    SampleTime, SignedAxis, SpecificForce,
};

let sample = InertialSample {
    sample_time: SampleTime::from_us(2404),
    specific_force: Measurement::Available(
        SpecificForce::from_ug([0, 0, 1_000_000]).unwrap(),
    ),
    angular_velocity: Measurement::Available(
        AngularVelocity::from_mdeg_s([0, 0, 0]).unwrap(),
    ),
    acceleration_aid: AccelerationAid::Absent,
};

// Example mounting, not a physical Adele mounting declaration.
let mounting = Mounting::new([
    SignedAxis::PosY,
    SignedAxis::NegX,
    SignedAxis::PosZ,
]).unwrap();
assert_eq!(
    mounting.sensor_to_body([10, 20, 30]).unwrap(),
    [20, -10, 30],
);
assert_eq!(sample.coherent_hint().unwrap(), None);
```

## Calibration (ATT-03)

Known parameters are validated value types (`AccelCalibration`,
`GyroCalibration`, `Calibration`); invalid values are rejected at
construction or in `with_*` modifications, never partially applied. Offsets:
accel +/-500,000 ug, gyro +/-20,000 mdeg/s; scales 900,000..=1,100,000 ppm;
`IDENTITY` is zero offsets and 1,000,000 ppm.

Per sensor axis: `corrected = round((raw - offset) * scale_ppm / 1_000_000)`,
nearest with ties away from zero, in i64. `Calibration::correct` works in the
sensor frame; `to_body` / `correct_and_mount` then apply the mounting.
Corrected domains: accel +/-20,000,000 ug per axis, gyro vector norm
<= 2,000,000 mdeg/s (`OutOfCorrectedDomain` otherwise). Missing, saturated
and invalid statuses are propagated; no value is substituted. A zero
accelerometer vector stays representable.

`Calibrator` estimates initial gyro offsets as the rounded mean of **source**
gyro rates (sensor frame), after `begin_gyro_bias` with an explicit
`ImmobilizationAssertion` and `Immobility::Maintained` on every sample. The
window is accepted on the first sample at least 2 s (real timestamps) after
the first; only the gyro offsets are then replaced, scales are unchanged. Any
violation rejects the window and keeps the previous parameters:

| Check | Measurement used | Limit |
| --- | --- | --- |
| Accelerometer norm | corrected (current accel calibration) | 1 g +/-0.05 g |
| Accelerometer range per axis | corrected | <= 30,000 ug |
| Gyro norm | scale-adjusted, offset not subtracted | <= 20,000 mdeg/s |
| Gyro range per axis | source | <= 1,000 mdeg/s |
| Estimated offset per axis | rounded mean of source rates | +/-20,000 mdeg/s |
| Interval | consecutive accepted timestamps | `CalibrationTiming`, default [1,000, 5,000] us, within [500, 10,000] |
| Samples | accepted | <= 4,001 |

Repeated or regressing timestamps, unavailable accel or gyro, interrupted
immobility, replaced parameters or `abort` reject the window. Gaps are not
bridged. `report()` exposes state, counts, real duration, extrema, estimate,
current parameters and the rejection reason.

Explicit `replace_calibration` installs the supplied validated parameters
and discards all previous session evidence, including timestamps, counts,
extrema and estimated offsets, even if the parameters are unchanged.
A collecting session becomes `Rejected(CalibrationReplaced)`; otherwise
the session becomes `Idle`. The timing configuration is retained.
A new explicit session is required to obtain another accepted estimate.

Physical limits: the assertion of immobility is a precondition, not a
measured fact; low gyro rates do not prove immobility (constant rotation or
steady motion can pass); constant acceleration is indistinguishable from tilt
or offset; one static pose cannot characterise accelerometer bias;
temperature effects and bias drift persist after calibration; this
calibration does not qualify a drift budget for future gyro-only operation.
There is no bias adaptation during motion.

All production operations are bounded, integer-only, `no_std`, allocation-free
and hardware-independent. License: MIT.
