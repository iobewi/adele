# ADELE-00 — Architecture and qualification boundaries

## Physical bench

- ESP32-S3, two BTT TMC2209 V1.3, two stepper motors.
- Pololu MinIMU-9 v5 / LSM6DS33, I2C 400 kHz, accelerometer and gyro ODR 416 Hz in the historical TMC-15 bench. LIS3MDL unused.
- Historical sample readiness and clipping checks are not a qualification of continuous closed-loop latency.
- Real sensor/motor direction and sign, inclination calibration, true acquisition timestamps and physical sensor behavior remain hardware-qualification items. The estimator and its logical integration have independent numerical and inert synthetic-input bench evidence.

## Modules

1. IMU HAL supplies coherent gyro/accel observations with timing and validity.
2. `attitude-estimator` yields reduced attitude (Q40 internal up vector, pitch and projected pitch rate), reference confidence and bounded lifecycle. No yaw estimate or actuator authority.
3. `pid-core` supplies reusable integer P/PI/PD/PID mathematics without robot units, clocks, sensors or actuators. The legacy stateless PD evaluator remains available.
4. `balance-control` owns sample validation, arming and fault state, feedback polarity, output limits and symmetric wheel-speed commands. It depends on `pid-core` and `attitude-estimator`, never the reverse. `EstimatedBalanceController` owns the estimator and enforces the combined timing and eligibility contracts. The default constructor retains the stateless PD law; the explicit stateful constructor uses measured pitch/rate before the historical motor polarity and integrates only after a real time origin. After a fault, disarm or new arm, the PID state is cleared; repeated arm while armed preserves history. The caller advances sample time only after acceptance. The stateful mode requires a microsecond interval representable as u32; the legacy mode retains its u64 domain.
5. Future independent real-time STEP/DIR generator applies the command.
6. The existing `rust-tmc2209` library configures and diagnoses the drivers; blocking verified UART transactions must not execute in the balance control critical path.

## Scheduling

Trigger one control step per **fresh** IMU sample, nominal 416 Hz (2.404 ms). The sample rate is an initial target, not a measured worst-case end-to-end loop deadline. Use monotonic timestamps, reject stale samples and sample time regressions. Use interrupt/timer-backed STEP generation independent from the I2C bus.

## Adaptive control roadmap

A future neural adaptation module will observe the controller and IMU history and propose a complete set of PID gains. `balance-control` will supervise gain acceptance and fallback; the network will have no actuator authority. The fast loop will remain a conventional regulator, including when adaptation is disabled. The generic PID supports separate preservation-only and explicit tracking methods. Future adaptation must expose only preservation, reject inappropriate Ki transitions, and constrain gain modulation. See [PID design](pid-design.md) for the numerical and adaptation contracts.

## Safety and scope

ADELE-00 is **not** authorized to enable motors. A control-library error must result in independent motor inhibition by the application; the library itself cannot manipulate ENN. Add a hardware-accessible independent motor power cut-off, controlled arming, watchdog, IMU fault detection, tilt cut-off and bounded acceleration before hardware tests. No balance claims, free-standing operation, or continuous UART motor control in this phase.

## Acceptance

- Independent wide-integer formula checks for P/PD and legacy balance behavior.
- Host tests for zero, sign, saturation, angular guard, stale/repeated sample, time reversal, irregular sampling, fault latch, re-arm.
- `cargo fmt --all --check`, `cargo clippy --all-targets -- -D warnings`, `cargo test`.
- `cargo check --target riscv32imafc-unknown-none-elf` where installed.
- Independent review before merge. The original ADELE-00 foundation was host-only. Subsequent ATT-08 timing campaigns used inert synthetic-input firmware, no physical motion; see [attitude qualification](attitude-qualification.md).
