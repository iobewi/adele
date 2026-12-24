#!/usr/bin/env python3
"""Compare two complete local SIM-07/08/09 campaign output trees for D1.

This is a reproducibility check, not an independent physics oracle.
Campaigns must separately exit successfully on the same binaries and manifest.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def require(condition, message):
    if not condition:
        raise ValueError(message)


def verify_campaigns(root):
    for stage, count in (("sim07", 104), ("sim08", 353)):
        directory = root / stage
        with (directory / "results.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        require(len(rows) == count, f"{stage}: expected {count} rows")
        seen = set()
        for row in rows:
            if stage == "sim07":
                key = (row["fixture"], row["phase"], int(row["angle_mdeg"]))
                name = f"{key[0]}-{key[1]}-{key[2]:+d}.txt.gz"
                require(row["screen"] in ("TRAJECTORY_PASS", "TRAJECTORY_FAIL"), f"{name}: incomplete")
                require(key[1] != "primary" or row["screen"] == "TRAJECTORY_PASS", f"{name}: primary failure")
            else:
                key = (row["fixture"], int(row["angle"]), row["case"])
                name = f"{key[0]}-{key[1]}-{key[2]}.trace.gz"
                require(row["classification"] in ("TRAJECTORY_PASS", "TRAJECTORY_FAIL", "PROTECTION_PASS"), f"{name}: incomplete")
                require(row["required"] != "True" or row["classification"] in ("TRAJECTORY_PASS", "PROTECTION_PASS"), f"{name}: mandatory failure")
                if row["grid_sha256"]:
                    grid = directory / name.replace(".trace.gz", ".grid.gz")
                    require(digest(grid) == row["grid_sha256"], f"{grid}: hash mismatch")
            require(key not in seen, f"{stage}: duplicate {key}")
            seen.add(key)
            require(digest(directory / name) == row["trace_sha256"], f"{name}: trace hash mismatch")
        if stage == "sim07":
            manifest = json.loads((directory / "freeze.json").read_text())
        else:
            manifest = json.loads((directory / "manifest.json").read_text())
        require(manifest["gains"] == {"F1": [1000000, 8000000, 10000], "F6": [500000, 8000000, 10000]}, f"{stage}: gains changed")
    directory = root / "sim09"
    summary = json.loads((directory / "summary.json").read_text())
    require(summary["pass"] is True, "sim09: failed campaign")
    hashes = summary["hashes"]
    require(bool(hashes) and set(hashes) == {p.name for p in directory.glob("*.csv")}, "sim09: missing observations")
    for name, checksum in hashes.items():
        require(digest(directory / name) == checksum, f"sim09: hash mismatch {name}")
    require((directory / "locked-beta.json").is_file(), "sim09: missing frozen beta")
    provenance = json.loads((root / "provenance.json").read_text())
    require(set(provenance["executables"]) == {"sim07_trial", "sim08_trial", "sim09_identify"}, "missing executable provenance")
    require(provenance["commit"] == summary["provenance"]["git_sha"], "commit mismatch")
    require(provenance["executables"]["sim09_identify"] == summary["provenance"]["executable_sha256"], "SIM-09 executable mismatch")
    for stage, filename in (("sim07", "freeze.json"), ("sim08", "manifest.json")):
        require(json.loads((root / stage / filename).read_text())["commit"] == provenance["commit"], f"{stage}: commit mismatch")


def inventory(root):
    return {str(p.relative_to(root)): digest(p) for p in sorted(root.rglob("*")) if p.is_file()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("first", type=Path)
    parser.add_argument("second", type=Path)
    args = parser.parse_args()
    require(args.first.resolve() != args.second.resolve(), "use two independent output trees")
    for root in (args.first, args.second):
        verify_campaigns(root)
    a, b = inventory(args.first), inventory(args.second)
    mismatches = sorted(name for name in a.keys() | b.keys() if a.get(name) != b.get(name))
    if mismatches:
        print("D1 FAIL:", *mismatches, sep="\n")
        return 1
    print(f"D1 replay: {len(a)} identical files (SHA-256); independent oracle and mutation verdicts still required")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError) as error:
        raise SystemExit(f"D1 FAIL: {error}") from error
