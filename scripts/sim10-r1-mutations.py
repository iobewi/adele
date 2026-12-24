#!/usr/bin/env python3
"""SIM-10-R1 local qualification probes. Never an automatic CI step."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
GATE = "a <= (1e-8 if b == 0 else .5*b)"
PY_MUTANTS = tuple(
    (f"i3_factor_{factor}", GATE, f"a <= (1e-8 if b == 0 else {factor}*b)")
    for factor in ("0.501", "0.51", "0.55", "0.59", "0.599", "0.601", "0.65", "1.0")
) + tuple(
    (f"i3_omit_{name}", GATE, f"({condition} or {GATE})")
    for name, condition in (
        ("angle", "limit == .01"),
        ("gyro", "limit == .05"),
        ("accel", "limit == .2"),
        ("gyro_accel", "limit != .01"),
    )
)

RUST_MUTANTS = (
    ("angle_relaxed_at_adapter_call", "src/closed_loop.rs",
     "            self.configuration(),",
     "            Config { max_abs_angle_mdeg: 80_000, ..self.configuration() },",
     "--lib", "sim10_r1_adapter_applies_angle_and_age_limits"),
    ("age_relaxed_at_adapter_call", "src/closed_loop.rs",
     "            self.configuration(),",
     "            Config { max_sample_age_us: 9000, ..self.configuration() },",
     "--lib", "sim10_r1_adapter_applies_angle_and_age_limits"),
    ("watchdog_bypassed_in_loop", "src/closed_loop/trial.rs",
     "advance_calendar_event(&mut actuator, &adapter, inputs, state, at, next)",
     "actuator.advance(inputs, state, at, next, false)",
     "--lib", "sim10_r1_watchdog_priority_in_actual_loop"),
    ("noise_tick_does_not_renew", "src/sensor_clock.rs",
     "next.sensor.renew_random(at - next.last_noise_ns, ideal)?;",
     "let _ = at - next.last_noise_ns;",
     "--test", "sensor", "sim10_r1_clocked_sensor_renews_noise_only_on_ticks"),
)


def mutate(path, before, after):
    source = path.read_text()
    if source.count(before) != 1:
        raise RuntimeError(f"nonunique mutation anchor in {path}")
    path.write_text(source.replace(before, after))


def python_probes():
    for name, before, after in PY_MUTANTS:
        with tempfile.TemporaryDirectory(prefix="sim10-r1-gate-") as directory:
            copy = Path(directory)
            for filename in ("sim09_checks.py", "test_sim09_checks.py"):
                shutil.copyfile(ROOT / "scripts" / filename, copy / filename)
            mutate(copy / "sim09_checks.py", before, after)
            result = subprocess.run(
                ["python3", "test_sim09_checks.py", "Gates.test_i3_relative_boundary_each_component"],
                cwd=copy, capture_output=True, text=True,
            )
            if (result.returncode == 0 or "Ran 1 test" not in result.stderr
                    or "FAILED (failures=" not in result.stderr):
                raise RuntimeError(f"{name}: not killed by assertion\n{result.stdout}\n{result.stderr}")
            print(f"{name}: KILLED", flush=True)


def rust_probes():
    for name, path, before, after, *target in RUST_MUTANTS:
        with tempfile.TemporaryDirectory(prefix="sim10-r1-mutant-") as directory:
            copy = Path(directory) / "repo"
            shutil.copytree(ROOT, copy, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
            mutate(copy / "crates/balance-sim" / path, before, after)
            result = subprocess.run(
                ["cargo", "test", "-p", "balance-sim", *target],
                cwd=copy, capture_output=True, text=True,
            )
            if (result.returncode == 0 or "running 1 test" not in result.stdout
                    or "test result: FAILED" not in result.stdout):
                raise RuntimeError(f"{name}: not killed by assertion\n{result.stdout}\n{result.stderr}")
            print(f"{name}: KILLED", flush=True)


if __name__ == "__main__":
    python_probes()
    rust_probes()
