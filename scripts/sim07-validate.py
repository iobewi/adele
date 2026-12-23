#!/usr/bin/env python3
"""Run held-out/diagnostic trials ONLY with a previously frozen manifest.

The manifest is not created by this program. It contains independent positive
Ki gains for F1/F6, exact code commit and evidence hashes. No retuning occurs.
Numeric finite-duration screening does not replace independent qualification.
"""
import argparse
import csv
import gzip
import hashlib
import importlib
import json
from pathlib import Path
import shutil
import subprocess

search = importlib.import_module("sim07-search")
PRIMARY = (-2500, -1500, 1500, 2500)
DIAGNOSTIC = tuple(sign * (625 + 120*j) for j in range(24) for sign in (-1, 1))


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def failed_evidence(phase, screen, checksum):
    """Diagnostic physical failures are data, incomplete evidence is not."""
    return (not checksum or screen not in ("TRAJECTORY_PASS", "TRAJECTORY_FAIL")
            or phase == "primary" and screen != "TRAJECTORY_PASS")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--freeze", type=Path, required=True)
    p.add_argument("--training", type=Path, required=True)
    p.add_argument("--modal", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    frozen = json.loads(a.freeze.read_text())
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    if subprocess.check_output(["git", "status", "--porcelain", "--untracked-files=no"], text=True).strip():
        p.error("tracked source differs from frozen commit")
    if frozen.get("commit") != commit or frozen.get("training_sha256") != digest(a.training) or frozen.get("modal_sha256") != digest(a.modal):
        p.error("frozen evidence does not match")
    gains = frozen["gains"]
    for fixture in ("F1", "F6"):
        values = gains[fixture]
        if len(values) != 3 or any(type(v) is not int or not 0 <= v <= 2**31 - 1 for v in values) or values[1] == 0:
            p.error(f"invalid frozen gains for {fixture}")
    a.output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(a.freeze, a.output / "freeze.json")
    subprocess.run(["cargo", "build", "--release", "-p", "balance-sim", "--example", "sim07_trial"], check=True)
    exe = Path("target/release/examples/sim07_trial").resolve()
    failed = False
    with (a.output / "results.csv").open("x", newline="") as stream:
        w = csv.writer(stream)
        w.writerow(["fixture", "phase", "angle_mdeg", "seed", "exit_code", "screen", "summary", "stderr", "trace_sha256"])
        for fixture in ("F1", "F6"):
            for phase, angles in (("primary", PRIMARY), ("diagnostic", DIAGNOSTIC)):
                for angle in angles:
                    seed = 2 if phase == "primary" else 3
                    trace = a.output / f"{fixture}-{phase}-{angle:+d}.txt"
                    result = subprocess.run([str(exe), fixture, str(angle), *map(str, gains[fixture]), str(seed), str(trace)], capture_output=True, text=True, check=False)
                    checksum = ""
                    if trace.exists() and trace.stat().st_size > 0:
                        compressed = trace.with_suffix(".txt.gz")
                        with trace.open("rb") as src, compressed.open("wb") as dst:
                            with gzip.GzipFile(filename="", fileobj=dst, mode="wb", mtime=0) as zipped:
                                shutil.copyfileobj(src, zipped)
                        checksum = digest(compressed)
                        trace.unlink()
                    screen = search.trajectory(result)
                    failed |= failed_evidence(phase, screen, checksum)
                    w.writerow([fixture, phase, angle, seed, result.returncode, screen, result.stdout.strip(), result.stderr.strip(), checksum])
                    stream.flush()
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
