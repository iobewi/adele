# Adele

Adele is an experimental self-balancing two-wheel robot controller.

The project is being developed in Rust. The control core is hardware-independent, `no_std` and integer-only. Hardware integration with the ESP32-S3, Pololu MinIMU-9 v5 (LSM6DS33) and two TMC2209 motor drivers will follow independently qualified steps.

License: **MIT**. See [LICENSE](LICENSE).

**Safety:** This repository is not a qualified autonomous motor controller. The controller has been tested on host and in an inert ESP32-S3 timing bench, not in physical closed-loop balancing. Do not energize motors or attempt free-standing balancing using this foundation alone.

## Workspace

- `attitude-estimator`: [reduced attitude estimator](crates/attitude-estimator/README.md), calibrated inertial samples, Q40 gyroscope propagation, complementary fusion and bounded gyro-only lifecycle.
- `pid-core`: reusable, integer-only [P, PI, PD and PID regulator](crates/pid-core/README.md).
- `balance-control`: robot-level orchestration, sample validation, fault handling and bounded wheel-speed demands, using `pid-core`; `EstimatedBalanceController` integrates the estimator with PD/PID and timing supervision.

- `balance-sim`: [host-only scientific simulation](crates/balance-sim/README.md), currently the algebraic planar mechanical model (SIM-02).

The planned neural adaptation will propose PID gains, not directly drive the motors. The regulator supports transactional changes, but the neural supervisor is not implemented.

See [architecture](docs/architecture.md), [PID design](docs/pid-design.md), [attitude design](docs/attitude-design.md), [ESP32-S3 integration](integration/esp32-s3/README.md) and the [attitude qualification summary](docs/attitude-qualification.md).

The default balance controller remains the qualified legacy PD law. The stateful PID mode requires explicit opt-in via `BalanceController::new_with_pid`; neither mode is authorized for motor operation before physical qualification.
