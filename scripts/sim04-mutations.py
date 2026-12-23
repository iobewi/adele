#!/usr/bin/env python3
"""SIM-04 reconstructed review families and temporal behavioral mutations.

Independent archive patch identity is not assumed. No compiler error is
counted as a killed mutant; all changes are made in a disposable copy.
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
# group, name, source, old, new, test target, test filter
M = []
def add(group, name, module, old, new, target="mechanics", filt="consolidation_cases::"):
    M.append((group, name, module, old, new, target, filt))

def mech(name, old, new):
    add("O4", name, "mechanics", old, new)

mech("absolute motor power", "let power = tau * relative_rate", "let power = tau * wheel_rate")
mech("double relative loss", "+ relative_torque * relative_rate", "+ 2.0 * relative_torque * relative_rate")
mech("omit relative loss", "+ relative_torque * relative_rate", "+ 0.0")
mech("reverse ground loss", "+ qx * v", "- qx * v")
mech("omit external force power", "+ force * v", "+ 0.0")
mech("reverse potential", "let potential = m * g * z;", "let potential = -m * g * z;")
mech("total energy", "let energy = kinetic + potential;", "let energy = kinetic - potential;")
mech("momentum", "let momentum = self.a * v + b * omega;", "let momentum = self.a * v - b * omega;")
mech("one-sided adhesion", "tangential.abs() > adhesion_limit", "tangential > adhesion_limit")
mech("normal equality", "lost_normal_contact: normal <= 0.0", "lost_normal_contact: normal < 0.0")
mech("adhesion equality", "tangential.abs() > adhesion_limit", "tangential.abs() >= adhesion_limit")
mech("body equality", "body_contact: clearance <= 0.0", "body_contact: clearance < 0.0")
mech("guard equality", "theta.abs() >= guard.value", "theta.abs() > guard.value")
mech("one-sided guard", "theta.abs() >= guard.value", "theta >= guard.value")
mech("reverse clearance sine", "r - sin * vertex[0].value", "r + sin * vertex[0].value")
mech("absolute rotor angle", "let rotor_angle = wheel_angle - theta;", "let rotor_angle = wheel_angle;")
mech("omit numerical residual", "if residual_x.abs() > RESIDUAL_LIMIT * rhs_x.abs().max(1.0)\n            || residual_theta.abs() > RESIDUAL_LIMIT * rhs_theta.abs().max(1.0)", "if false && (residual_x.abs() > RESIDUAL_LIMIT * rhs_x.abs().max(1.0)\n            || residual_theta.abs() > RESIDUAL_LIMIT * rhs_theta.abs().max(1.0))")
mech("omit final finite guard", "if !finite(&[\n            wheel_angle,", "if false && !finite(&[\n            wheel_angle,")

def motor(name, old, new):
    add("m1", name, "motor", old, new, filt="motor_cases::")

motor("omit left detent energy", "sample.energy_j + left.detent_energy_j + right.detent_energy_j", "sample.energy_j + right.detent_energy_j")
motor("omit right detent energy", "sample.energy_j + left.detent_energy_j + right.detent_energy_j", "sample.energy_j + left.detent_energy_j")
motor("omit left detent work", "(left.detent_nm + right.detent_nm) * rate", "right.detent_nm * rate")
motor("omit right detent work", "(left.detent_nm + right.detent_nm) * rate", "left.detent_nm * rate")
motor("omit passive friction from transmitted", "electromagnetic + detent + friction", "electromagnetic + detent")
motor("duplicate left wheel", "left.transmitted_nm + right.transmitted_nm", "left.transmitted_nm + left.transmitted_nm")
motor("yaw ignored", "yaw == YawConstraint::None && left.transmitted_nm != right.transmitted_nm", "left.transmitted_nm != right.transmitted_nm")
motor("omit axle force", "axle_force_n: loads.axle_force_n,", "axle_force_n: 0.0,")
motor("omit body moment", "body_moment_nm: loads.body_moment_nm,", "body_moment_nm: 0.0,")
motor("reverse relative rate", "let rate = state.velocity_m_s / radius - state.pitch_rate_rad_s;", "let rate = state.pitch_rate_rad_s - state.velocity_m_s / radius;")
motor("omit passive phase", "steps * rotor_angle_rad + passive.phase_rad.value", "steps * rotor_angle_rad")
motor("omit friction smoothing", "rotor_rate_rad_s / passive.smoothing_rad_s.value", "rotor_rate_rad_s")
motor("friction relative to field", "rotor_rate_rad_s / passive.smoothing_rad_s.value", "(rotor_rate_rad_s - command.rate_rad_s) / passive.smoothing_rad_s.value")
motor("disabled nonzero rate", "|| (!command.enabled && command.rate_rad_s != 0.0)", "|| false")
motor("nonfinite pulse rate", "|| !rate_rad_s.is_finite()", "|| false")
motor("invalid pulse direction", "|| !matches!(direction, -1 | 1)", "|| false")
motor("unrepresentable phase increment", "|| position == self.position_rad()", "|| false")
motor("nonfinite sync origin", "if !rotor_angle_rad.is_finite() {", "if false {")
motor("nonfinite electrical frequency", "|| !frequency.is_finite()", "|| false")
motor("nonfinite raw torque", "if !raw.is_finite() {", "if false {")
motor("nonfinite passive output", "if ![\n            available,", "if false && ![\n            available,")
# Exact previously surviving SIM-03 mutations from the SIM-04 independent archive.
motor("N01 nonfinite command", "if !command.position_rad.is_finite()", "if false && !command.position_rad.is_finite()")
motor("N02 nonfinite rotor", "            || !rotor_angle_rad.is_finite()\n            || !rotor_rate_rad_s.is_finite()\n", "")
motor("N06 nonfinite pair energy or power", "if !energy_j.is_finite() || !power_w.is_finite()", "if false")

def temporal(name, module, old, new, target="scheduler", filt=""):
    add("T", name, module, old, new, target, filt)

temporal("freshness equality", "scheduler", "if age > self.timing.max_age_us {", "if age >= self.timing.max_age_us {")
temporal("gyro equality", "scheduler", ">= GYRO_LIMIT_US", "> GYRO_LIMIT_US")
temporal("estimator budget equality", "scheduler", "if now_us - active.entry / NS_PER_US > SOFTWARE_BUDGET_US {\n            self.latch(Fault::EstimatorDeadline", "if now_us - active.entry / NS_PER_US >= SOFTWARE_BUDGET_US {\n            self.latch(Fault::EstimatorDeadline")
temporal("control budget equality", "scheduler", "if now_us - active.entry / NS_PER_US > SOFTWARE_BUDGET_US {\n                    Err(Fault::ControlDeadline)", "if now_us - active.entry / NS_PER_US >= SOFTWARE_BUDGET_US {\n                    Err(Fault::ControlDeadline)")
temporal("anchor at completion", "scheduler", "self.gate.anchor_us = sample_us;", "self.gate.anchor_us = now_us;")
temporal("inhibit ignores coincident step", "drive", "if inhibit && boundary == end_ns {", "if false && inhibit && boundary == end_ns {", "mechanics", "time_cases::scheduler_watchdog_precedes_coincident_step")
temporal("ignore unresolved phase excursion", "integrator", "let excessive = excessive_phase_excursion(result.sample, &trial);", "let excessive = false;", "mechanics", "time_cases::n1_refuses_unresolvable_multiwell_jump")

failed = []
with tempfile.TemporaryDirectory(prefix="adele-sim04-mutations-") as directory:
    work = Path(directory) / "workspace"
    shutil.copytree(ROOT, work, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
    for target, filt in sorted({(m[-2], m[-1]) for m in M}):
        subprocess.run(["cargo", "test", "-p", "balance-sim", "--test", target, filt], cwd=work, check=True, stdout=subprocess.DEVNULL)
    for group, name, module, old, new, target, filt in M:
        source = work / f"crates/balance-sim/src/{module}.rs"
        original = source.read_text()
        if original.count(old) != 1:
            raise RuntimeError(f"mutation anchor not unique: {group}/{name}")
        source.write_text(original.replace(old, new))
        result = subprocess.run(["cargo", "test", "-p", "balance-sim", "--test", target, filt], cwd=work, capture_output=True, text=True)
        log = result.stdout + result.stderr
        killed = result.returncode != 0 and "test result: FAILED" in log
        print(f"{group}/{name}: {'DETECTED' if killed else 'SURVIVED / BLOCKED'}", flush=True)
        if not killed:
            print(log)
            failed.append(f"{group}/{name}")
        source.write_text(original)
for group in sorted({m[0] for m in M}):
    total = sum(m[0] == group for m in M)
    missed = sum(f.startswith(group + "/") for f in failed)
    print(f"{group}: {total-missed}/{total} reconstructed behavioral mutants detected")
if failed:
    sys.exit(1)
