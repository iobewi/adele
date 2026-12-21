# attitude-estimator

Hardware-independent integer inertial measurement and reduced-attitude building
blocks. ATT-02 implements only sample representation and mounting. No attitude
estimate, calibration, prediction, fusion or validity for motor operation is
provided yet. See [ATT design](../../docs/attitude-design.md).

- Source specific force: three signed micro-g components, each within +/-16g.
- Source angular velocity: three signed millidegrees/s components, each within
  +/-2000 deg/s. Corrected vector-norm limits are a later stage.
- Source samples use a caller-provided monotonic microsecond timestamp and
  explicit independent accel/gyro acquisition status. Saturated, missing or
  invalid observations carry no numeric payload.
- Sensor-axis calibration (future ATT-03) precedes mounting. Body coordinates:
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

All production operations are bounded, integer-only, `no_std`, allocation-free
and hardware-independent. License: MIT.
