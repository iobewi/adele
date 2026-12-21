# NN-00 — Neural gain adaptation

Status: planned; no implementation yet.

Independent neural inference and supervised gain proposals; passive observation first, bounded joint gain region, slew limits and nominal fallback. Demonstrate benefit over fixed PID.

Prerequisites: ADELE-00 merged and preceding applicable stages independently qualified. Rebase onto the qualified main before implementation. Rust no_std, integer arithmetic, no allocation or unsafe in embedded cores. Independent review before merge.
