//! Observation-file interface and separate forward-only ambiguity fixtures.
use balance_sim::closed_loop::{self, Fixture as LoopFixture};
use balance_sim::identify::{self, Fixture, Noise, Sample};
use balance_sim::integrator::{self, Limits, Plant};
use balance_sim::mechanics::{Loads, Mechanics, Quantity, State};
use balance_sim::motor::{ExternalLoads, YawConstraint};
use balance_sim::sensor::{self, Kinematics};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn times() -> Vec<u64> {
    (0..=83)
        .map(|i| i * 1_000_000_000 / 416)
        .chain([identify::HORIZON_NS])
        .collect()
}

fn forward(case: &str, theta: f64) -> Result<()> {
    let mut p = closed_loop::mechanics()?.parameters().clone();
    let mut torque = 0.04;
    let q = Quantity::synthetic;
    match case {
        "F1" => {}
        "F3-2" | "F3-3" | "F3-1.7" => {
            let k: f64 = case[3..].parse()?;
            p.body_mass_kg = q(p.body_mass_kg.value * k);
            p.wheel_mass_kg = q(p.wheel_mass_kg.value * k);
            p.wheel_inertia_kg_m2 = q(p.wheel_inertia_kg_m2.value * k);
            p.body_inertia_com_kg_m2 = q(p.body_inertia_com_kg_m2.value * k);
            torque *= k;
        }
        "CE1" => {
            p.wheel_mass_kg = q(0.7);
            p.wheel_inertia_kg_m2 = q(0.0005);
        }
        "CE2" => {
            p.body_mass_kg = q(1.5);
            p.wheel_mass_kg = q(1.0);
            p.body_inertia_com_kg_m2 = q(0.015);
            p.com_height_m = q(0.2);
        }
        "free" | "held" | "excited" => {}
        _ => return Err("unknown forward fixture".into()),
    }
    let model = Mechanics::new(p)?;
    let mut state = State {
        pitch_rad: theta,
        ..State::default()
    };
    let motor = closed_loop::motor(LoopFixture::DynamicF6)?;
    let phase = motor.synchronized_phase(-theta)?;
    let plant = if matches!(case, "free" | "held" | "excited") {
        Plant::Steppers {
            model: &model,
            motors: [&motor; 2],
            commands: [phase.command(case != "free", 0.0); 2],
            loads: ExternalLoads::default(),
            yaw: YawConstraint::None,
        }
    } else {
        Plant::Mechanics {
            model: &model,
            loads: Loads {
                motor_torque_nm: torque,
                ..Loads::default()
            },
        }
    };
    let mut drive =
        balance_sim::drive::Drive::synchronized_slewed(&model, &motor, state, 0, 15_000, 20.0)?;
    if case == "excited" {
        drive.authorize(true, 500)?;
    }
    let mut at = 0;
    for t in times() {
        let point = if case == "excited" {
            let r = drive.advance_to(
                &model,
                &motor,
                t,
                ExternalLoads::default(),
                Limits::default(),
            )?;
            if r.termination.is_some()
                || drive.synchronism().slipped()
                || drive.synchronism().persistent_loss()
            {
                return Err("excitation stopped".into());
            }
            state = r.state;
            r.sample
        } else {
            let r = integrator::advance(plant, state, at, t, Limits::default())?;
            if r.termination.is_some() {
                return Err("unsupported forward prefix".into());
            }
            state = r.state;
            r.sample
        };
        let imu = sensor::forward(&model, Kinematics::from_supported(state, point.mechanics)?)?;
        println!(
            "{t},{},{},{},{},{},{}",
            imu.accel_m_s2[0],
            imu.accel_m_s2[1],
            imu.accel_m_s2[2],
            imu.gyro_rad_s[0],
            imu.gyro_rad_s[1],
            imu.gyro_rad_s[2]
        );
        at = t;
    }
    Ok(())
}

fn read_rows(path: &str) -> Result<Vec<Sample>> {
    std::fs::read_to_string(path)?
        .lines()
        .map(|line| {
            let s: Vec<_> = line.split(',').collect();
            if s.len() != 7 {
                return Err("expected time_ns and six calibrated SI channels".into());
            }
            Ok(Sample {
                time_ns: s[0].parse()?,
                accel_m_s2: [s[1].parse()?, s[2].parse()?, s[3].parse()?],
                gyro_rad_s: [s[4].parse()?, s[5].parse()?, s[6].parse()?],
            })
        })
        .collect()
}

fn fixture(angle: f64) -> Fixture {
    Fixture {
        gravity: 9.80665,
        offset_x_m: 0.0,
        offset_z_m: 0.1,
        initial_pitch_rad: angle,
        anchored_gravity_only: true,
    }
}

fn main() -> Result<()> {
    let a: Vec<_> = std::env::args().skip(1).collect();
    match a.as_slice() {
        [cmd,case,angle] if cmd=="forward" => forward(case,angle.parse()?),
        [cmd,angle,beta] if cmd=="predict" => {
            for p in identify::predict(fixture(angle.parse()?),beta.parse()?,&times())? {
                let s=p.sample;
                println!("{},{},{},{},{},{},{},{}",s.time_ns,p.pitch_rad,s.accel_m_s2[0],s.accel_m_s2[1],s.accel_m_s2[2],s.gyro_rad_s[0],s.gyro_rad_s[1],s.gyro_rad_s[2]);
            }
            Ok(())
        }
        [cmd,angle,gyro,accel,path] if cmd=="fit" => {
            let e=identify::fit(fixture(angle.parse()?),&read_rows(path)?,Noise{gyro_sigma:gyro.parse()?,accel_sigma:accel.parse()?})?;
            println!("{},{},{}",e.beta,e.normalized_sse,e.whitened_sensitivity);
            if let Some([l,h])=e.profile_95 {println!("{l},{h}");}
            Ok(())
        }
        [cmd,kind,angle,beta] if cmd=="pid" => {
            let f=match kind.as_str() {
                "F1"=>LoopFixture::IdealF1,
                "F6"=>LoopFixture::DynamicF6,
                _=>return Err("unknown PID fixture".into()),
            };
            let t=closed_loop::trial::run_synthetic_beta(f,angle.parse()?,92001,60_000_000_000,beta.parse()?)?;
            println!("{:?},{},{},{},{},{},{},{},{},{},{}",t.stop,t.duration_ns,t.peak_pitch_deg,t.peak_after_two_s_deg,t.rms_after_two_s_deg.unwrap_or(-1.0),t.applied_samples,t.saturated_samples,t.effort_steps2_s,t.peak_displacement_m,t.final_state.velocity_m_s,t.settling_ns.map_or(-1,|x|x as i64));
            Ok(())
        }
        _=>Err("usage: forward CASE angle | predict angle beta | fit angle gyro_sigma accel_sigma observation_csv | pid F1|F6 angle_mdeg beta".into()),
    }
}
