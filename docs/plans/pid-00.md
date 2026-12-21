# PID-00 — Generic PID regulator

Status: planned; no implementation yet.

Specify numerical contracts; implement P/PI/PD/PID, actual dt, anti-windup, saturation, atomic gain updates and bumpless transitions. Qualify debug/release and embedded targets.

Prerequisites: ADELE-00 merged and preceding applicable stages independently qualified. Rebase onto the qualified main before implementation. Rust no_std, integer arithmetic, no allocation or unsafe in embedded cores. Independent review before merge.
