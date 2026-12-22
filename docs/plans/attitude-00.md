# ATT-00 — Attitude estimator

Status: ATT-01 through ATT-08-R2 implemented and independently qualified in
stages, with documented limitations. ATT-09 final independent qualification
PASS on `45933db688b59ea8b10bc2b7c7825604c2809fa6`: 12/12 review controls and
22/22 frozen criteria. Merge subject to maintainer approval; no motor
authorization is granted.

Integer accelerometer/gyro fusion, calibration, fresh samples at nominal
416 Hz, timing and fault contracts. The reduced attitude estimator and its
PD/PID integration are implemented; the firmware/physical control loop and
neural supervisor are outside this scope.

- [Design and frozen acceptance criteria](../attitude-design.md)
- [Qualification summary and final review gate](../attitude-qualification.md)
- [ESP32-S3 placement and application requirements](../../integration/esp32-s3/README.md)

Rust `no_std`, integer arithmetic, no allocation or unsafe in embedded cores.
Independent final review completed. Physical qualification remains separate.
