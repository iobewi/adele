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

# Exact independent temporal survivors with deterministic regression witnesses.
temporal('exact m7: integrator travail non cumule', 'integrator', 'result.work_j += trial.work;', 'result.work_j = trial.work;', 'mechanics', 'time_cases::drive_tracks_internal')
temporal('exact m7: integrator pas maximal 20 ms admis', 'integrator', 'limits.max_step_ns > 2_000_000', 'limits.max_step_ns > 20_000_000', 'mechanics', 'time_cases::rejects_bad_time_and_budget')
temporal('exact m7: clock desactivation garde le reste', 'clock', '        self.rate = 0;\n        self.remainder = 0;', '        self.rate = 0;', 'mechanics', 'time_cases::pulse_clock_inhibit')
temporal('exact m7: clock ecretage negatif omis', 'clock', 'requested.clamp(-self.limit, self.limit)', 'requested.min(self.limit)', 'mechanics', 'time_cases::pulse_clock_inhibit')
temporal("exact m7: clock saut d'impulsion accepte", 'clock', 'if edge.is_some_and(|next| time_ns > next) {', 'if false {', 'mechanics', 'time_cases::pulse_clock_inhibit')
temporal('exact m7: clock alerte redatee', 'clock', 'self.warning_since_ns.or(Some(time_ns))', 'Some(time_ns)', 'mechanics', 'time_cases::warning_deadline')
temporal('exact m7: clock alerte non effacee', 'clock', '} else {\n            None\n        };\n        next.time_ns', '} else {\n            self.warning_since_ns\n        };\n        next.time_ns', 'mechanics', 'time_cases::warning_deadline')
temporal('exact m7: clock multi-puits compte un', 'clock', 'difference.unsigned_abs())\n                .ok_or(Error::Overflow)?;\n        } else', '1)\n                .ok_or(Error::Overflow)?;\n        } else', 'mechanics', 'time_cases::warning_deadline')
temporal('exact m7: slew desactivation garde le reste', 'slew', '        self.target = 0;\n        self.remainder = 0;', '        self.target = 0;', 'slew', 'disable_discards')
temporal('exact m7: drive reprise apres contact', 'drive', '                next.enabled = false;\n                next.stopped = true;\n                break;\n            }\n            if inhibit', '                next.enabled = false;\n                break;\n            }\n            if inhibit', 'mechanics', 'time_cases::drive_tracks_internal')
temporal('exact m7: drive travail non cumule', 'drive', 'report.work_j += segment.work_j;', 'report.work_j = segment.work_j;', 'mechanics', 'time_cases::drive_tracks_internal')
temporal('exact m7: drive moteur reste actif apres inhibition', 'drive', '                next.clock.inhibit_at(boundary)?;\n                next.enabled = false;', '                next.clock.inhibit_at(boundary)?;', 'mechanics', 'time_cases::driver_inhibit_does_not_evaluate')
temporal('exact m7: scheduler episode non controle a la fin', 'scheduler', '.and_then(|()| Gate::check_episode(gyro_origin_us, now_us))\n            .and_then', '.and_then', 'scheduler', 'gyro_episode_expires_between')
temporal('exact m7: scheduler contact non verrouille', 'scheduler', '            next.latch(Fault::Contact, &mut events);\n            *drive = plant;', '            *drive = plant;', 'mechanics', 'time_cases::scheduler_inhibits_unrequested_motion')
temporal('exact m7: scheduler desactivation sans demande omise', 'scheduler', '        if self.gate.demand.is_none() {\n            plant.authorize(false, 0)?;\n        }', '', 'mechanics', 'time_cases::scheduler_inhibits_unrequested_motion')

temporal('exact m7: slew acceleration arrondie au-dessus', 'slew', '(acceleration_steps_s2 * 1e6).floor()', '(acceleration_steps_s2 * 1e6).ceil()', 'slew', 'acceleration_quantization')
temporal('exact m7: drive STEP non observe', 'drive', '                report.sample = next.plant(model, motor, loads).evaluate(next.state)?;\n                let phase = report.sample.motors.ok_or(Error::NonfiniteCalculation)?[0].phase;\n                next.tracker.observe(boundary, phase)?;\n            }\n        }', '                report.sample = next.plant(model, motor, loads).evaluate(next.state)?;\n            }\n        }', 'mechanics', 'time_cases::drive_observes_each_step')
temporal('exact m7: drive evenements internes non suivis', 'drive', 'next.tracker.observe(event.time_ns, event.after[0])?;', 'let _ = event;', 'mechanics', 'time_cases::drive_latches_transient_internal')
temporal('exact m7: drive origine absolue', 'drive', 'state.position_m / model.parameters().wheel_radius_m.value - state.pitch_rad', 'state.position_m / model.parameters().wheel_radius_m.value', 'mechanics', 'time_cases::drive_observes_each_step')
temporal('exact m7: constraint ideal : passif omis', 'constraint', 'motor_torque_nm: 2.0 * (wheel.detent_nm + wheel.friction_nm)', 'motor_torque_nm: 0.0', 'mechanics', 'time_cases::ideal_motor_accounts_for_passive')
temporal('exact m7: constraint ideal : hors courbe admis', 'constraint', 'if !wheel.rotor_in_domain || !wheel.command_in_domain {', 'if false {', 'mechanics', 'time_cases::ideal_motor_accounts_for_passive')
temporal('exact m7: constraint ideal : detente gardee dans P', 'constraint', 'sample.power_w - 2.0 * wheel.detent_nm * rate,\n                    None', 'sample.power_w,\n                    None', 'mechanics', 'time_cases::ideal_motor_accounts_for_passive')

temporal('exact m7: scheduler resultat perime applique', 'scheduler', 'if self.gate.fault.is_some() || generation != self.gate.generation {', 'if self.gate.fault.is_some() {', 'scheduler', 'obsolete_transport_cannot_win')
temporal('exact m7: scheduler inhibition externe non vue par le moteur', 'scheduler', '.range((at, 0, 0)..=(at, 0, u64::MAX))', '.range((at, 9, 0)..=(at, 9, u64::MAX))', 'mechanics', 'time_cases::scheduler_external_inhibit_wins')
temporal("exact m7: scheduler rejet rafraichit l'ancre", 'scheduler', 'self.log(events, Kind::Dropped);', 'self.log(events, Kind::Dropped); self.gate.anchor_us = active.ticket.acquired / NS_PER_US;', 'scheduler', 'dropped_callback_does_not_extend')
temporal('exact m7: scheduler origine gyro renouvelable', 'scheduler', 'if old != new {', 'if false {', 'scheduler', 'gyro_only_origin_cannot_be_renewed')
temporal('exact m7: scheduler age non controle a la projection', 'scheduler', 'let check = self.gate.check_age(sample_us, now_us).and_then(|()| {', 'let check = Ok(()).and_then(|()| {', 'scheduler', 'stale_reordered_sample')
temporal('exact m7: scheduler priorite transport avant fin', 'scheduler', 'Self::Transport { .. } => 6', 'Self::Transport { .. } => 1', 'scheduler', 'obsolete_transport_cannot_win')
temporal('exact m7: scheduler charge appliquee trop tot', 'scheduler', 'plant.advance_to(model, motor, at, self.loads, limits)?', 'plant.advance_to(model, motor, at, next.queue.first_key_value().map_or(self.loads, |(_, a)| if let Action::Disturbance(l) = a { *l } else { self.loads }), limits)?', 'mechanics', 'time_cases::scheduler_external_inhibit_wins')

# Exact R1 survivor semantics, reanchored to the R2 probe helper.
temporal("m10: grazing check removed", "integrator", "        || possible_contact_return(start, first.end, second.end, trial.end)\n", "", "mechanics", "time_cases::m5_r2_archived")
temporal("m10: curvature allowance removed", "integrator", "minimum <= 2.0 * (c[i] - d[i]).abs() + 0.5 * curvature", "minimum <= 0.0", "lib", "angular_margin_and_curvature_allowance")
temporal("m10: half-step stages ignored", "integrator", "    probe_changed\n        || excessive_phase_excursion(start, first)", "    let _ = probe_changed; false\n        || excessive_phase_excursion(start, first)", "lib", "isolated_half_step_stage")
temporal("m10: angular margin ignored", "integrator", "guard.value - state.pitch_rad.abs()", "{ let _ = state; guard.value }", "lib", "angular_margin_and_curvature_allowance")
temporal("m10: jam monitor mutated on error", "integrator", "    let mut next = *monitor;\n    let result = advance_with(", "    let mut next = *monitor; monitor.observe(start_ns, command.rate_rad_s, 0.0).map_err(Error::Clock)?;\n    let result = advance_with(", "mechanics", "time_cases::r2_jam_monitor_rejects")
temporal("m10: gap accepted", "integrator", "if monitor.time_ns() != start_ns {", "if monitor.time_ns() > start_ns {", "mechanics", "time_cases::r2_jam_monitor_rejects")
temporal("R2: passive internal step cap removed", "integrator", "limits.max_step_ns.min(STEPPER_MAX_STEP_NS)", "limits.max_step_ns", "mechanics", "time_cases::m5_r2_passive_step_limit")

temporal("R3: no cap without passive motor", "integrator", "Plant::Steppers { .. } => limits.max_step_ns.min(STEPPER_MAX_STEP_NS),", "Plant::Steppers { motors, .. } if motors.iter().any(|motor| motor.parameters().passive.is_some()) => limits.max_step_ns.min(STEPPER_MAX_STEP_NS),", "mechanics", "time_cases::m5_r3_f2_f6_without_passive")
temporal("R3: exterior minimum ignored", "integrator", "slope.abs() < 3.0 * curvature", "slope.abs() < 2.0 * curvature", "lib", "nearby_exterior_minimum_requires_subdivision")

def test_args(target, filt):
    selection = ["--lib"] if target == "lib" else ["--test", target]
    return ["cargo", "test", "-p", "balance-sim", *selection, filt]

failed = []
with tempfile.TemporaryDirectory(prefix="adele-sim04-mutations-") as directory:
    work = Path(directory) / "workspace"
    shutil.copytree(ROOT, work, ignore=shutil.ignore_patterns(".git", "target", "__pycache__"))
    for target, filt in sorted({(m[-2], m[-1]) for m in M}):
        subprocess.run(test_args(target, filt), cwd=work, check=True, stdout=subprocess.DEVNULL)
    for group, name, module, old, new, target, filt in M:
        source = work / f"crates/balance-sim/src/{module}.rs"
        original = source.read_text()
        if original.count(old) != 1:
            raise RuntimeError(f"mutation anchor not unique: {group}/{name}")
        source.write_text(original.replace(old, new))
        result = subprocess.run(test_args(target, filt), cwd=work, capture_output=True, text=True)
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
