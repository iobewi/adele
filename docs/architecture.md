# ADELE-00 — Architecture and qualification boundaries

## Physical bench

- ESP32-S3, two BTT TMC2209 V1.3, two stepper motors.
- Pololu MinIMU-9 v5 / LSM6DS33, I2C 400 kHz, accelerometer and gyro ODR 416 Hz in the historical TMC-15 bench. LIS3MDL unused.
- Historical sample readiness and clipping checks are not a qualification of continuous closed-loop latency.
- Direction/sign conventions, inclination calibration, true acquisition timestamps and sensor fusion are not yet qualified.

## Modules

1. IMU HAL supplies coherent gyro/accel observations with timing and validity.
2. Attitude estimator (future ADELE-01) yields a pitch angle and pitch rate.
3. `balance-control` computes a clamped, signed symmetric wheel-speed command.
4. Future independent real-time STEP/DIR generator applies the command.
5. The existing `rust-tmc2209` library configures and diagnoses the drivers; blocking verified UART transactions must not execute in the balance control critical path.

## Scheduling

Trigger one control step per **fresh** IMU sample, nominal 416 Hz (2.404 ms). The sample rate is an initial target, not a measured worst-case end-to-end loop deadline. Use monotonic timestamps, reject stale samples and sample time regressions. Use interrupt/timer-backed STEP generation independent from the I2C bus.

## Safety and scope

ADELE-00 is **not** authorized to enable motors. A control-library error must result in independent motor inhibition by the application; the library itself cannot manipulate ENN. Add a hardware-accessible independent motor power cut-off, controlled arming, watchdog, IMU fault detection, tilt cut-off and bounded acceleration before hardware tests. No balance claims, free-standing operation, or continuous UART motor control in this phase.

## Acceptance

- Host tests for zero, sign, saturation, angular guard, stale/repeated sample, time reversal, irregular sampling, fault latch, re-arm.
- `cargo fmt --all --check`, `cargo clippy --all-targets -- -D warnings`, `cargo test`.
- `cargo check --target riscv32imafc-unknown-none-elf` where installed.
- Independent review before merge. No IDLab, flash or motion.
