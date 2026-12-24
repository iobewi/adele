#!/usr/bin/env python3
"""SIM-09 local campaign. Independent DOP853 data; Rust inverse model sees only CSV."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import platform
import scipy

import numpy as np
from scipy.integrate import solve_ivp
from sim09_checks import (TRAIN, HELD, SEEDS, SCALE_FACTORS, scale_parameters,
                          i1_gate, estimate_pass, i2_gate, prediction_gate, angle_consistency)

G = 9.80665
BETA = 4 * G
WRONG = 1.2 * BETA
T_NS = np.r_[np.arange(84, dtype=np.int64)*1_000_000_000//416, 200_000_000]
T = T_NS * 1e-9
SIGMA = np.array([.02]*3+[.002]*3)


def anchored(angle, detent=0., friction=0., beta=BETA):
    """External axle constraint, phi=-theta, no electrical hold. Independent oracle."""
    def acceleration(theta, omega):
        return beta*np.sin(theta) - 2*(detent*np.sin(200*theta)
                                     + friction*np.tanh(omega/.01))/.075

    sol = solve_ivp(lambda _, y: [y[1], acceleration(*y)], (0., .2), [angle, 0.],
                    t_eval=T, method="DOP853", rtol=2e-13, atol=2e-14,
                    max_step=.0002)
    if not sol.success or sol.y.shape[1] != len(T) or np.max(np.abs(sol.y[0])) >= np.pi/3:
        raise ValueError("unsupported anchored prefix")
    theta, omega = sol.y
    alpha = acceleration(theta, omega)
    obs = np.array([-G*np.sin(theta)+.1*alpha, np.zeros_like(theta),
                    G*np.cos(theta)-.1*omega**2, np.zeros_like(theta),
                    omega, np.zeros_like(theta)]).T
    return theta, obs


def mobile(params, angle):
    """Independent lumped-parameter oracle for I1 (no contact after prefix)."""
    m, mw, jw, inertia, l, tau = params
    A, C = m+mw+jw/.05**2, inertia+m*l*l

    def accelerations(theta, omega):
        b = m*l*np.cos(theta)
        rhs = [tau/.05 + m*l*np.sin(theta)*omega**2, -tau+m*G*l*np.sin(theta)]
        return np.linalg.solve([[A, b], [b, C]], rhs)

    def rhs(_, y):
        _, theta, v, omega = y
        return [v, omega, *accelerations(theta, omega)]

    sol = solve_ivp(rhs, (0.,.2), [0.,angle,0.,0.], t_eval=T,
                    method="DOP853", rtol=2e-13, atol=2e-14, max_step=.0005)
    if not sol.success or sol.y.shape[1] != len(T):
        raise ValueError("mobile oracle failed")
    _, theta, _, omega = sol.y
    acc = np.array([accelerations(q,w) for q,w in zip(theta,omega)])
    xdd, alpha = acc.T
    z = np.zeros_like(theta)
    return np.array([xdd*np.cos(theta)-G*np.sin(theta)+.1*alpha,z,
                     xdd*np.sin(theta)+G*np.cos(theta)-.1*omega**2,z,omega,z]).T


def calibration():
    """Known six static poses with independent affine synthetic axis calibration."""
    gravity = G*np.vstack([np.eye(3), -np.eye(3)])
    scale = np.array([1.003,.997,1.005])
    bias = np.array([.021,-.012,.037])
    raw = gravity*scale+bias
    est_bias = (raw[:3].diagonal()+raw[3:].diagonal())/2
    est_scale = (raw[:3].diagonal()-raw[3:].diagonal())/(2*G)
    gyro_bias = np.array([.001,-.002,.0005])
    gyro_static = np.tile(gyro_bias,(6,1))
    gyro_est = gyro_static.mean(axis=0)
    corrected = (raw-est_bias)/est_scale
    return {"accel_bias":est_bias.tolist(),"accel_scale":est_scale.tolist(),
            "gyro_bias":gyro_est.tolist(),
            "max_static_error":float(np.max(np.abs(corrected-gravity)))}


def compare(truth_theta, obs, prediction):
    # Vector RMS for each quantity; component sums, not averaged over zero axes.
    return np.array([np.sqrt(np.mean((truth_theta-prediction[:,1])**2)),
                     np.sqrt(np.mean(np.sum((obs[:,3:]-prediction[:,5:8])**2,axis=1))),
                     np.sqrt(np.mean(np.sum((obs[:,:3]-prediction[:,2:5])**2,axis=1)))])


def singular_diagnostics():
    p = np.array([2.,.5,.001,.03,.15,.04])
    def diagnose(p, angle, known_torque):
        columns=[]
        for i in range(len(p)-int(known_torque)):
            lo,hi=p.copy(),p.copy()
            lo[i]*=1-1e-4
            hi[i]*=1+1e-4
            columns.append(((mobile(hi,angle)-mobile(lo,angle))/(2e-4)).ravel())
        j=np.column_stack(columns)
        s=np.linalg.svd(j,compute_uv=False)
        w=np.linalg.svd(j/np.tile(SIGMA,len(T))[:,None],compute_uv=False)
        return {"scaled_singular_values":s.tolist(),"algebraic_rank":int(np.sum(s>1e-6*s[0])) if s[0]>0 else 0,
                "noise_whitened_singular_values":w.tolist(),
                "practical_directions_at_one_percent_one_sigma":int(np.sum(.01*w>=1.))}
    base=mobile(p,.05)
    # Exact profile through the scale ambiguity, and through known-torque
    # lump-equivalent mass/moment partitions. No fabricated mass intervals.
    scale_errors=[mobile(scale_parameters(p,k),.05)-base for k in SCALE_FACTORS]
    lump_errors=[]
    for m in (1.5,1.75,2.):
        l=.3/m
        inertia=.075-m*l*l
        # A fixed; choose an arbitrary positive Jw and solve mw instead.
        jw=.001
        mw=2.9-m-jw/.05**2
        lump_errors.append(mobile([m,mw,jw,inertia,l,.04],.05)-base)
    zero=p.copy()
    zero[-1]=0.
    return {"unknown_torque":diagnose(p,.05,False),"known_torque":diagnose(p,.05,True),
            "no_excitation":diagnose(zero,0.,True),
            "scale_profile_whitened":[float(np.linalg.norm(e/SIGMA)) for e in scale_errors],
            "scale_profile_max_si":[float(np.max(np.abs(e))) for e in scale_errors],
            "lumped_profile_whitened":[float(np.linalg.norm(e/SIGMA)) for e in lump_errors],
            "lumped_profile_max_si":[float(np.max(np.abs(e))) for e in lump_errors]}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--exe",type=Path)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    if args.exe is None:
        subprocess.run(["cargo","build","--release","-p","balance-sim","--example","sim09_identify"],cwd=root,check=True)
    exe=(args.exe or root/"target/release/examples/sim09_identify").resolve()
    out=args.output
    out.mkdir(parents=True,exist_ok=False)
    def run(*a):
        return subprocess.run([str(exe),*map(str,a)],check=True,text=True,capture_output=True).stdout
    def load(*a):
        return np.loadtxt(run(*a).splitlines(),delimiter=",",ndmin=2)
    def save_obs(name,obs):
        path=out/(name+".csv")
        np.savetxt(path,np.column_stack([T_NS,obs]),delimiter=",",fmt=["%d"]+["%.17g"]*6)
        return path
    def fit(name,angle,obs,noisy,reference_beta=BETA):
        path=save_obs(name,obs)
        try:
            lines=run("fit",angle,.002 if noisy else 0.,.02 if noisy else 0.,path).splitlines()
        except subprocess.CalledProcessError as e:
            return {"case":name,"angle":angle,"status":"REJECTED","reason":e.stderr.strip()}
        beta,sse,sensitivity=map(float,lines[0].split(","))
        return {"case":name,"angle":angle,"status":"ESTIMATE","beta":beta,
                "relative_error":abs(beta/reference_beta-1),"signed_relative_error":beta/reference_beta-1,
                "sse":sse,"sensitivity":sensitivity,
                "profile95":list(map(float,lines[1].split(","))) if len(lines)>1 else None}
    provenance={"git_sha":subprocess.check_output(["git","rev-parse","HEAD"],cwd=root,text=True).strip(),
                "cargo_lock_sha256":hashlib.sha256((root/"Cargo.lock").read_bytes()).hexdigest(),
                "rustc":subprocess.check_output(["rustc","-Vv"],text=True).strip(),
                "target":platform.platform(),"numpy":np.__version__,"scipy":scipy.__version__,
                "executable_sha256":hashlib.sha256(exe.read_bytes()).hexdigest()}
    results={"schema":1,"provenance":provenance,"manifest":{"beta_oracle":BETA,"wrong_beta":WRONG,"train_angles":TRAIN,
             "held_angles":HELD,"noise_seeds":SEEDS,"sigma":SIGMA.tolist(),"time_ns":T_NS.tolist()},
             "calibration":calibration(),"I1":{},"I2":[],"I3":[],"passive":[],"diagnostics":{}}
    i1=results["I1"]
    f1=load("forward","F1",.05)
    if f1.shape!=(len(T),7) or not np.array_equal(f1[:,0],T_NS):
        raise ValueError("I1 incomplete reference")
    save_obs("I1-F1",f1[:,1:])
    i1["cases"]={}
    for case in ("F3-2","F3-3","F3-1.7","CE1","CE2"):
        x=load("forward",case,.05)
        if x.shape!=f1.shape or not np.array_equal(x[:,0],T_NS):
            raise ValueError("I1 incomplete prefix")
        save_obs("I1-"+case,x[:,1:])
        i1["cases"][case]=float(np.max(np.abs(x[:,1:]-f1[:,1:])))
    i1["oracle_error"]=float(np.max(np.abs(f1[:,1:]-mobile([2.,.5,.001,.03,.15,.04],.05))))
    i1["rank"]=singular_diagnostics()
    i1["pass"]=i1_gate(i1["cases"],i1["oracle_error"],i1["rank"])
    for case in ("free","held","excited"):
        for angle in (-.05,.05):
            name=f"{case}-{angle:+}"
            try:
                trace=load("forward",case,angle)
                if trace.shape!=(len(T),7): raise ValueError("incomplete")
                save_obs(name,trace[:,1:])
                results["diagnostics"][name]={"status":"SUPPORTED","fit":"NOT_AUTHORIZED"}
            except (subprocess.CalledProcessError,ValueError) as e:
                results["diagnostics"][name]={"status":"STOPPED","reason":str(e)}
    for angle in TRAIN:
        _,obs=anchored(angle)
        results["I2"].append(fit(f"train-{angle:+}",angle,obs,False))
        for seed in SEEDS:
            rng=np.random.Generator(np.random.PCG64(np.random.SeedSequence([seed,TRAIN.index(angle)])))
            results["I2"].append(fit(f"noisy-{angle:+}-{seed}",angle,obs+rng.normal(size=obs.shape)*SIGMA,True))
    clean=[r for r in results["I2"] if r["case"].startswith("train-")]
    counts={str(a):sum(estimate_pass(r) for r in results["I2"] if r["case"].startswith(f"noisy-{a:+}-")) for a in TRAIN}
    results["I2_pass"]=i2_gate(clean,counts)
    # Separate anti-truth challenges; they never contribute to the locked F4 beta.
    results["anti_truth"]=[]
    for b in (20.,50.,60.):
        for angle in (-.05,.15):
            _,obs=anchored(angle,beta=b)
            results["anti_truth"].append(fit(f"anti-truth-{b}-{angle:+}",angle,obs,False,b))
    results["anti_truth_pass"]=len(results["anti_truth"])==6 and all(estimate_pass(r) for r in results["anti_truth"])
    results["nominal_angle_consistency"]=[
        dict(seed=seed,**angle_consistency([r for r in results["I2"] if r["case"].startswith("noisy-")
                                           and r["case"].endswith(f"-{seed}")]))
        for seed in SEEDS]
    results["I2_noisy_success"]=counts
    if all(r["status"]=="ESTIMATE" for r in clean):
        beta=float(np.mean([r["beta"] for r in clean]))
        results["locked_beta"]=beta
        # Freeze the candidate before opening the held-out trajectories.
        (out/"locked-beta.json").write_text(json.dumps({"beta":beta,"wrong_beta":WRONG},sort_keys=True)+"\n")
        for angle in HELD:
            theta,obs=anchored(angle)
            save_obs(f"held-{angle:+}",obs)
            wrong=compare(theta,obs,load("predict",angle,WRONG))
            candidate=compare(theta,obs,load("predict",angle,beta))
            mutant_pass=prediction_gate(wrong,wrong)
            noisy_est=[r["beta"] for r in results["I2"] if r["case"].startswith("noisy-") and r["status"]=="ESTIMATE"]
            noisy_predictions=[load("predict",angle,b) for b in noisy_est]
            noisy_errors=[compare(theta,obs,p) for p in noisy_predictions]
            rng=np.random.Generator(np.random.PCG64(93001+HELD.index(angle)))
            held_noisy=obs+rng.normal(size=obs.shape)*SIGMA
            save_obs(f"held-noisy-{angle:+}",held_noisy)
            noisy_obs_errors=[compare(theta,held_noisy,p) for p in noisy_predictions]
            noise_floor=compare(theta,held_noisy,np.column_stack([T_NS,theta,obs]))
            results["I3"].append({"angle":angle,"wrong_rmse":wrong.tolist(),"identified_rmse":candidate.tolist(),
                                  "noisy_estimate_max_rmse":np.max(noisy_errors,axis=0).tolist() if noisy_errors else None,
                                  "noisy_observation_max_rmse":np.max(noisy_obs_errors,axis=0).tolist() if noisy_obs_errors else None,
                                  "noise_floor_rmse":noise_floor.tolist(),
                                  "pass":prediction_gate(candidate,wrong) and not mutant_pass,"wrong_model_mutant_pass":mutant_pass})
    results["I3_pass"]=len(results["I3"])==4 and all(r["pass"] for r in results["I3"])
    results["pid_comparison"]=[]
    results["pid_numerical_sensitivity"]=[]
    if "locked_beta" in results:
        for fixture in ("F1","F6"):
            for angle in (-2000,2000):
                for label,b in (("wrong_nominal",WRONG),("identified_conditional",results["locked_beta"])):
                    # Do not attribute effort or displacement differences to beta
                    # from a single F6 trajectory. Probe tiny roundoff-scale changes.
                    offsets=(-2e-13,-1e-13,0.,1e-13,2e-13) if fixture=="F6" else (0.,)
                    sweep=[]
                    for offset in offsets:
                        candidate=b*(1.+offset)
                        try:
                            fields=run("pid",fixture,angle,candidate).strip().split(",")
                            if len(fields)!=11:
                                raise ValueError("incomplete PID summary")
                            keys=("stop","duration_ns","peak_deg","peak_after_two_deg","rms_deg",
                                  "applied","saturated","effort","peak_displacement_m","final_velocity_m_s","settling_ns")
                            values=[fields[0]]+[float(v) for v in fields[1:]]
                            r=dict(zip(keys,values))
                        except (subprocess.CalledProcessError,ValueError) as e:
                            r={"stop":"ERROR","reason":str(e)}
                        r.update(fixture=fixture,angle_mdeg=angle,role=label,beta=candidate,
                                 relative_perturbation=offset,assumption="all synthetic parameters except COM inertia known")
                        sweep.append(r)
                        if offset==0.:
                            results["pid_comparison"].append(r)
                    if fixture=="F6":
                        metrics={}
                        for key in ("peak_after_two_deg","effort","peak_displacement_m","final_velocity_m_s"):
                            values=[r[key] for r in sweep if key in r]
                            metrics[key]=[min(values),max(values)] if values else None
                        results["pid_numerical_sensitivity"].append(dict(fixture=fixture,angle_mdeg=angle,
                            role=label,trials=sweep,ranges=metrics))
    results["pid_interpretation"]=("Roundoff-scale beta changes can strongly affect F6 effort and drift. "
        "Single-trajectory effort/displacement differences are not evidence of improvement.")
    results["passive_noisy"]=[]
    for angle in TRAIN:
        reference,refobs=anchored(angle)
        for label,td,tc in (("detent",.03,0.),("friction",0.,.005),("combined",.03,.005)):
            theta,obs=anchored(angle,td,tc)
            row=fit(f"mismatch-{label}-{angle:+}",angle,obs,False)
            row.update({"detent_nm":td,"friction_nm":tc,"max_pitch_delta":float(np.max(np.abs(theta-reference))),
                        "gyro_delta_rms":float(np.sqrt(np.mean((obs[:,4]-refobs[:,4])**2))),
                        "accel_delta_rms":float(np.sqrt(np.mean(np.sum((obs[:,:3]-refobs[:,:3])**2,axis=1)))),
                        "gyro_noise_sigma":.002,"accel_axis_noise_sigma":.02,
                        "physical_transfer":"BLOCKED"})
            results["passive"].append(row)
            for seed in SEEDS:
                rng=np.random.Generator(np.random.PCG64(np.random.SeedSequence([94001,seed,TRAIN.index(angle)])))
                noisy=obs+rng.normal(size=obs.shape)*SIGMA
                fitted=fit(f"passive-noisy-{label}-{angle:+}-{seed}",angle,noisy,True)
                fitted.update(effect=label,seed=seed,physical_transfer="BLOCKED")
                if fitted["status"]=="ESTIMATE":
                    fitted["profile_contains_true_beta"]=(fitted["profile95"][0]<=BETA<=fitted["profile95"][1])
                    fitted["model_bias_warning"]=abs(fitted["signed_relative_error"])>.01
                results["passive_noisy"].append(fitted)
    results["passive_angle_consistency"]=[
        dict(effect=label,seed=seed,**angle_consistency([r for r in results["passive_noisy"]
                                                       if r["effect"]==label and r["seed"]==seed]))
        for label in ("detent","friction","combined") for seed in SEEDS]
    results["passive_noisy_summary"]=[]
    for label in ("detent","friction","combined"):
        for angle in TRAIN:
            rows=[r for r in results["passive_noisy"] if r["effect"]==label and r["angle"]==angle]
            accepted=[r for r in rows if r["status"]=="ESTIMATE"]
            biases=[r["signed_relative_error"] for r in accepted]
            results["passive_noisy_summary"].append(dict(effect=label,angle=angle,total=len(rows),
                accepted=len(accepted),rejected=len(rows)-len(accepted),
                signed_bias_range=[min(biases),max(biases)] if biases else None,
                true_beta_covered=sum(r["profile_contains_true_beta"] for r in accepted)))
    results["passive_prediction_limit"]=("A single noisy angle may absorb friction into beta with a narrow "
        "conditional interval; cross-angle consistency is a diagnostic only. Physical transfer BLOCKED.")
    # Quantify metadata bias separately, never used to fit the frozen data.
    _,obs=anchored(.05)
    rng=np.random.Generator(np.random.PCG64(95001))
    noisy=obs+rng.normal(size=obs.shape)*SIGMA
    biased=noisy.copy()
    biased[:,4]+=.005
    results["metadata_bias"]=[
        fit("metadata-pose-plus-1mrad",.051,noisy,True),
        fit("metadata-gyro-plus-5mrad-s",.05,biased,True)]
    _,zero=anchored(0.)
    results["diagnostics"]["zero_excitation"]=fit("zero-excitation",0.,zero,False)
    results["diagnostics"]["zero_excitation_pass"]=results["diagnostics"]["zero_excitation"]["status"]=="REJECTED"
    results["pass"]=bool(i1["pass"] and results["I2_pass"] and results["anti_truth_pass"] and results["I3_pass"] and results["diagnostics"]["zero_excitation_pass"])
    results["hashes"]={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(out.glob("*.csv"))}
    (out/"summary.json").write_text(json.dumps(results,indent=2,sort_keys=True,allow_nan=False)+"\n")
    return 0 if results["pass"] else 1


if __name__=="__main__":
    raise SystemExit(main())
