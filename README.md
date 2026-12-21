# Adele

Adele is an experimental self-balancing two-wheel robot controller.

The project is being developed in Rust. The control core is hardware-independent, `no_std` and integer-only. Hardware integration with the ESP32-S3, Pololu MinIMU-9 v5 (LSM6DS33) and two TMC2209 motor drivers will follow independently qualified steps.

License: **MIT**. See [LICENSE](LICENSE).

**Safety:** This repository is not a qualified autonomous motor controller. Initial development is simulation/host-only. Do not energize motors or attempt free-standing balancing using the foundation alone.

## Workspace

- `attitude-estimator`: [integer inertial samples, mounting and acceleration-aid contracts](crates/attitude-estimator/README.md); estimator algorithms are not implemented yet.
- `pid-core`: reusable, integer-only [P, PI, PD and PID regulator](crates/pid-core/README.md).
- `balance-control`: robot-level orchestration, sample validation, fault handling and bounded wheel-speed demands, using `pid-core`.

The planned neural adaptation will propose PID gains, not directly drive the motors. The regulator supports transactional changes, but the neural supervisor is not implemented.

See [architecture](docs/architecture.md) and [PID design](docs/pid-design.md).

The default balance controller remains the qualified legacy PD law. The stateful PID mode requires explicit opt-in via `BalanceController::new_with_pid`; neither mode is authorized for motor operation before physical qualification.
