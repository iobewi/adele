#!/usr/bin/env python3
"""Preliminary, training-only sweep. No held-out access or gain freezing.

A successful finite-duration trajectory is NOT C2: the modal check is still
required. All errors are retained rather than interpreted as passed trials.
"""
import argparse
import csv
import itertools
import subprocess
from pathlib import Path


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
        w.writerow(["fixture", "angle_mdeg", "kp_num", "ki_num", "kd_num", "seed", "exit_code", "raw_summary", "stderr"])
        for fixture, kp, ki, kd, angle in itertools.product(("F1", "F6"), a.kp, a.ki, a.kd, (-2000, 2000)):
            for integral in (ki, 0):
                values = [fixture, angle, kp, integral, kd, 1]
                result = subprocess.run([str(exe), *map(str, values)], capture_output=True, text=True, check=False)
                w.writerow([*values, result.returncode, result.stdout.strip(), result.stderr.strip()])
                stream.flush()


if __name__ == "__main__":
    main()
