# HW-00 — Hardware integration

Status: planned; no implementation yet.

Integrate IMU, independent STEP/DIR generation and TMC2209 configuration. Qualify watchdog, motor inhibition and staged bench tests before free-standing operation.

Prerequisites: ADELE-00 merged and preceding applicable stages independently qualified. Rebase onto the qualified main before implementation. Rust no_std, integer arithmetic, no allocation or unsafe in embedded cores. Independent review before merge.
