#!/usr/bin/env python3
"""Synthetic local ingress fixture; no real hardware or measured values."""
import json
import time


def main():
    start = time.monotonic()
    for i in range(301):
        target = start + i / 60
        time.sleep(max(0.0, target - time.monotonic()))
        now = i * 1_000_000 // 60
        ended = i == 300
        frame = {
            "version": 1,
            "stream_id": "stub",
            "sequence": i,
            "source_kind": "real",
            "time_us": now,
            "run_state": "ended" if ended else "running",
            "end_reason": "completed" if ended else None,
            "operation": {"state": "unknown", "stop_reason": None},
            "attitude": {
                "state": "valid", "fault": None, "sample_time_us": now,
                "up_q30": [0, 0, 1 << 30], "upright_hemisphere": True,
                "pitch_mdeg": 0, "pitch_rate_mdeg_s": 0,
                "corrected_gyro_mdeg_s": [0, 0, 0], "raw_score_q16": 65536,
                "effective_score_q16": 65536, "reference_ready": True,
                "gyro_only_budget_available": False,
            },
            "acquisition": None,
            "wheels": None,
        }
        print(json.dumps(frame, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
