# ATT-00 — Attitude estimator

Status: planned; no implementation yet.

Integer accelerometer/gyro fusion, calibration, fresh samples at nominal 416 Hz, timing and fault contracts. Qualify against independent reference traces.

Prerequisites: ADELE-00 merged and preceding applicable stages independently qualified. Rebase onto the qualified main before implementation. Rust no_std, integer arithmetic, no allocation or unsafe in embedded cores. Independent review before merge.
