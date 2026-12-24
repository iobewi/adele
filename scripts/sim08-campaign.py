#!/usr/bin/env python3
"""Local independent-qualification runner, never a CI job. No gain selection."""
import argparse
import csv
import gzip
import hashlib
import importlib
import json
import math
from pathlib import Path
import shutil
import subprocess
from types import SimpleNamespace

screen = importlib.import_module("sim07-search")
ANGLES = (-2500, -1500, 1500, 2500)
GAINS = {"F1": [1000000, 8000000, 10000], "F6": [500000, 8000000, 10000]}


def modal(fixture, case):
    # Same exploratory linear model as SIM-07, with changed physical
    # coefficients from the registered one-factor manifest.
    m = importlib.import_module("sim07-modal")
    body, inertia, height = 2., .03, .15
    for name in ("Mass", "Inertia", "Height"):
        if case.startswith(name):
            factor = 1 + int(case[len(name):]) / 100
            if name == "Mass":
                body *= factor
            elif name == "Inertia":
                inertia *= factor
            else:
                height *= factor
    old = m.A, m.B, m.C, m.G, m.D, m.E
    try:
        m.A, m.B, m.C, m.G = body + .5 + .001 / m.R**2, body*height, inertia+body*height**2, body*m.GRAVITY*height
        m.D = m.A*m.R**2 + 2*m.B*m.R + m.C
        m.E = m.R*(m.A*m.R + m.B)
        return m.evaluate(fixture, GAINS[fixture], True)
    finally:
        m.A, m.B, m.C, m.G, m.D, m.E = old


def paired(reference, perturbed):
    """Use exact common 100 us grid, reject missing coverage of the gate."""
    maximum = recovery = 0.
    count = 0
    with reference.open() as a, perturbed.open() as b:
        for x, y in zip(a, b):
            ta, pa = x.strip().split(",")
            tb, pb = y.strip().split(",")
            if ta != tb or int(ta) != count * 100_000:
                raise ValueError("unmatched grid")
            t = int(ta)
            error = abs(float(pa) - float(pb))
            if not math.isfinite(error):
                raise ValueError("nonfinite grid")
            maximum = max(maximum, error)
            if 6_100_000_000 <= t <= 8_100_000_000:
                recovery = max(recovery, error)
            count += 1
        # Both full-length trials must have all the points, including t=0.
        complete = count == 600_001 and not a.readline() and not b.readline()
    return maximum, recovery, complete


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def compress(path, keep=False):
    if not path.is_file() or path.stat().st_size == 0:
        return ""
    dest = path.with_suffix(path.suffix + ".gz")
    with path.open("rb") as src, dest.open("wb") as out:
        with gzip.GzipFile(filename="", fileobj=out, mode="wb", mtime=0) as zipped:
            shutil.copyfileobj(src, zipped)
    if not keep:
        path.unlink()
    return digest(dest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=8)
    args = parser.parse_args()
    sha = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    if subprocess.check_output(["git", "status", "--porcelain", "--untracked-files=no"], text=True).strip():
        parser.error("tracked source differs from HEAD")
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "manifest.json").write_text(json.dumps({"commit": sha, "seed": args.seed, "gains": GAINS, "angles": ANGLES, "contact_negative_control": {"fixture": "F6", "angle": 2000, "gains": [1000000, 0, 10000]}}, indent=2))
    subprocess.run(["cargo", "build", "--release", "-p", "balance-sim", "--example", "sim08_trial"], check=True)
    exe = str(Path("target/release/examples/sim08_trial").resolve())
    failed = False
    with (args.output / "results.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["fixture", "angle", "case", "required", "classification", "modal", "peak_deviation_deg", "recovery_peak_deg", "summary", "stderr", "trace_sha256", "grid_sha256"])
        for fixture in GAINS:
            manifest = [line.split(";") for line in subprocess.check_output([exe, fixture, "list"], text=True).splitlines()]
            # Modal evidence for required subset only, independent of angle.
            modes = {}
            for case, required in manifest:
                if required == "true":
                    modes[case] = modal(fixture, case)
            (args.output / f"{fixture}-modal.json").write_text(json.dumps(modes, indent=2))
            for angle in ANGLES:
                reference = None
                baseline_ok = False
                for case, required in manifest:
                    # Separate PD engineering negative control, never a PID candidate.
                    if case == "contact-guard" and angle != 1500:
                        continue
                    actual_angle = 2000 if case == "contact-guard" else angle
                    prefix = args.output / f"{fixture}-{actual_angle}-{case}"
                    r = subprocess.run([exe, fixture, case, str(actual_angle), str(args.seed), str(prefix)], capture_output=True, text=True)
                    fields = r.stdout.strip().split(";")
                    classification = screen.trajectory(SimpleNamespace(returncode=r.returncode, stdout=";".join(fields[:18])))
                    trace, grid = Path(str(prefix)+".trace"), Path(str(prefix)+".grid")
                    modal_pass = modes.get(case, {}).get("exploratory_pass", "")
                    peak = recovery = ""
                    mandatory = required == "true" or case in ("nominal", "matched", "pulse+1", "pulse-1")
                    if case == "matched":
                        reference = grid
                        baseline_ok = (classification == "TRAJECTORY_PASS" and len(fields) == 20
                                       and abs(float(fields[18])) <= 1e-6)
                        if not baseline_ok:
                            classification = "TRAJECTORY_FAIL"
                    elif case.startswith("pulse") and reference and reference.exists() and grid.exists():
                        try:
                            peak, recovery, complete = paired(reference, grid)
                            if mandatory:
                                impulse = float(fields[18])
                                settling = int(fields[14])
                                if not (baseline_ok and complete and recovery <= .2
                                        and 0 <= settling <= 6_100_000_000
                                        and abs(impulse-int(case[5:])*.1) <= 1e-6):
                                    classification = "TRAJECTORY_FAIL"
                        except (ValueError, IndexError, OSError):
                            classification = "INCOMPLETE"
                    if case in ("pulse+1", "pulse-1") and (peak == "" or recovery == ""):
                        classification = "INCOMPLETE"
                    if required == "true" and not modal_pass:
                        classification = "TRAJECTORY_FAIL"
                    if case == "drop8" and (len(fields) != 20 or not fields[0].startswith("Control(") or int(fields[19]) == 0):
                        classification = "TRAJECTORY_FAIL"
                        mandatory = True
                    if case == "contact-guard":
                        mandatory = True
                        classification = ("PROTECTION_PASS" if r.returncode == 0 and len(fields) == 20
                                          and fields[0] == "Contact" else "TRAJECTORY_FAIL")
                    checksum = compress(trace)
                    grid_hash = compress(grid, keep=case == "matched")
                    failed |= (not checksum or classification not in ("TRAJECTORY_PASS", "TRAJECTORY_FAIL", "PROTECTION_PASS")
                               or (mandatory and classification not in ("TRAJECTORY_PASS", "PROTECTION_PASS") and case != "drop8")
                               or (case == "drop8" and mandatory))
                    writer.writerow([fixture, actual_angle, case, mandatory, classification, modal_pass, peak, recovery, r.stdout.strip(), r.stderr.strip(), checksum, grid_hash])
                    stream.flush()
                if reference and reference.exists():
                    reference.unlink()
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
