#!/usr/bin/env python3
"""Preliminary, training-only sweep. No held-out access or gain freezing.

A successful finite-duration trajectory is NOT C2: the modal check is still
required. All errors are retained rather than interpreted as passed trials.
"""
import argparse
import csv
import itertools
import math
import subprocess
from pathlib import Path


def trajectory(result):
    """Finite-duration screen only; never a modal or C2/C3 verdict."""
    if result.returncode:
        return "ERROR"
    try:
        stop, ns, _, _, peak, late, rms, samples, saturation, *_ = result.stdout.strip().split(";")
        metrics = list(map(float, (peak, late, rms)))
        if not all(map(math.isfinite, metrics)):
            return "INCOMPLETE"
        return ("TRAJECTORY_PASS" if stop == "Horizon" and int(ns) == 60_000_000_000
                and metrics[0] <= 10 and metrics[1] <= 1 and metrics[2] <= 0.5
                and int(samples) > 0 and int(saturation) * 10 <= int(samples) else "TRAJECTORY_FAIL")
    except (ValueError, ZeroDivisionError):
        return "INVALID_SUMMARY"

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--kp", type=int, nargs="+", default=[250_000, 500_000, 1_000_000])
    p.add_argument("--ki", type=int, nargs="+", default=[4_000_000, 8_000_000, 16_000_000])
    p.add_argument("--kd", type=int, nargs="+", default=[10_000, 25_000, 50_000])
    a = p.parse_args()
    if any(v <= 0 for v in a.ki) or any(v < 0 for v in a.kp + a.kd):
        p.error("positive Ki and nonnegative Kp/Kd required")
    subprocess.run(["cargo", "build", "--release", "-p", "balance-sim", "--example", "sim07_trial"], check=True)
    exe = Path("target/release/examples/sim07_trial").resolve()
    with a.output.open("x", newline="") as stream:
        w = csv.writer(stream)
        w.writerow(["fixture", "angle_mdeg", "kp_num", "ki_num", "kd_num", "seed", "exit_code", "screen", "raw_summary", "stderr"])
        for fixture, kp, ki, kd, angle in itertools.product(("F1", "F6"), a.kp, a.ki, a.kd, (-2000, 2000)):
            for integral in (ki, 0):
                values = [fixture, angle, kp, integral, kd, 1]
                result = subprocess.run([str(exe), *map(str, values)], capture_output=True, text=True, check=False)
                w.writerow([*values, result.returncode, trajectory(result), result.stdout.strip(), result.stderr.strip()])
                stream.flush()


if __name__ == "__main__":
    main()
