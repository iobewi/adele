# ATT-00 — Attitude estimator

Status: ATT-01 through ATT-08-R2 implemented and independently qualified in
stages, with documented limitations. ATT-09 final independent qualification
is pending; PR #7 remains Draft and no merge or motor authorization is granted.

Integer accelerometer/gyro fusion, calibration, fresh samples at nominal
416 Hz, timing and fault contracts. The reduced attitude estimator and its
PD/PID integration are implemented; the firmware/physical control loop and
neural supervisor are outside this scope.

- [Design and frozen acceptance criteria](../attitude-design.md)
- [Qualification summary and final review gate](../attitude-qualification.md)
- [ESP32-S3 placement and application requirements](../../integration/esp32-s3/README.md)

Rust `no_std`, integer arithmetic, no allocation or unsafe in embedded cores.
Independent final review before merge. Physical qualification remains separate.
