//! Experimental producer-side planar odometry, NOT wired into v1 or control.
//! Every estimate is conditional on rolling without slip or missed steps.
//! No position or absolute heading measurement is claimed.
use crate::state::{Ingress, OptionalStatus};
use serde_json::Value;
use std::f64::consts::TAU;
use std::num::NonZeroU64;

const MAX_AGE_US: u64 = 7_000;
// Proposed GUI-06a gates, not changes to the frozen v1 contract.
const MAX_INTERVAL_US: u64 = 100_000;
const MAX_PITCH_MDEG: i64 = 30_000;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Unavailable {
    RejectedFrame,
    NotRunning,
    Inhibited,
    NotArmed,
    WheelsUnavailable,
    AttitudeUnavailable,
    NotCoincident,
    Stale,
    NonPlanar,
    ChangedRepeatedSample,
    Gap,
    StepRateExceeded,
    // Outside the proposed short-interval planar integration domain.
    OutsideDomain,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConditionalMotion {
    pub origin_sample_us: u64,
    pub previous_sample_us: u64,
    pub sample_us: u64,
    pub left_arc_m: f64,
    pub right_arc_m: f64,
    pub forward_m_s: f64,
    pub wheel_yaw_rad_s: f64,
    // Mean endpoint gyro projection on world up. Diagnostic only.
    pub gyro_up_rad_s: f64,
    pub yaw_disagreement_rad_s: f64,
    // Local segment frame; heading zero is arbitrary.
    pub x_m: f64,
    pub y_m: f64,
    pub relative_heading_rad: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotionObservation {
    Unavailable(Unavailable),
    Baseline { sample_us: u64 },
    NoNewSample,
    Conditional(ConditionalMotion),
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Sample {
    time_us: u64,
    pitch_rad: f64,
    gyro_up_rad_s: f64,
    counts: [i64; 2],
    radius_m: [f64; 2],
    pulses: [u64; 2],
    track_m: f64,
}

fn sample(v: &Value, wheels: OptionalStatus) -> Result<Sample, Unavailable> {
    if v["run_state"] != "running" {
        return Err(Unavailable::NotRunning);
    }
    match v["operation"]["state"].as_str() {
        Some("armed") => {}
        Some("inhibited") => return Err(Unavailable::Inhibited),
        _ => return Err(Unavailable::NotArmed),
    }
    if wheels != OptionalStatus::Available {
        return Err(Unavailable::WheelsUnavailable);
    }
    let a = &v["attitude"];
    if a["state"] != "valid" || a["reference_ready"] != true {
        return Err(Unavailable::AttitudeUnavailable);
    }
    let w = &v["wheels"];
    let t = w["sample_time_us"].as_u64().expect("accepted wheels");
    if a["sample_time_us"].as_u64() != Some(t) {
        return Err(Unavailable::NotCoincident);
    }
    if v["time_us"].as_u64().expect("accepted frame") - t > MAX_AGE_US {
        return Err(Unavailable::Stale);
    }
    let pitch = a["pitch_mdeg"].as_i64().ok_or(Unavailable::NonPlanar)?;
    let up: [f64; 3] = std::array::from_fn(|i| {
        a["up_q30"][i].as_i64().expect("accepted up vector") as f64 / (1_u64 << 30) as f64
    });
    if a["upright_hemisphere"] != true
        || pitch.abs() > MAX_PITCH_MDEG
        || up[1].abs() > 1_f64.to_radians().sin()
    {
        return Err(Unavailable::NonPlanar);
    }
    let gyro_up_rad_s = up
        .iter()
        .enumerate()
        .map(|(i, u)| {
            u * (a["corrected_gyro_mdeg_s"][i]
                .as_i64()
                .expect("accepted corrected gyro") as f64
                / 1000.0)
                .to_radians()
        })
        .sum();
    let sides = [&w["left"], &w["right"]];
    Ok(Sample {
        time_us: t,
        pitch_rad: (pitch as f64 / 1000.0).to_radians(),
        gyro_up_rad_s,
        counts: sides.map(|side| side["emitted_steps"].as_i64().expect("accepted counter")),
        radius_m: sides
            .map(|side| side["radius_um"].as_u64().expect("accepted radius") as f64 * 1e-6),
        pulses: sides.map(|side| {
            side["steps_per_revolution"]
                .as_u64()
                .expect("accepted pulses")
        }),
        track_m: w["track_width_um"].as_u64().expect("accepted track") as f64 * 1e-6,
    })
}

/// Owns an independent v1 ingress validator and a local estimate segment.
/// Construct a fresh instance when selecting a different producer. No
/// transport or browser time is used. Gaps never bridge segment coordinates.
/// The caller supplies the actual configured STEP emission ceilings, in
/// pulses/s per side, not a demanded or measured average speed. Any change
/// requires a new producer epoch and a fresh preview.
pub struct MotionPreview {
    max_steps_per_s: [NonZeroU64; 2],
    ingress: Ingress,
    epoch: Option<String>,
    previous: Option<Sample>,
    origin_us: u64,
    x: f64,
    y: f64,
    heading: f64,
}

impl MotionPreview {
    /// Explicit nonzero limits: there is no invented default actuator rate.
    pub fn new(max_steps_per_s: [NonZeroU64; 2]) -> Self {
        Self {
            max_steps_per_s,
            ingress: Ingress::default(),
            epoch: None,
            previous: None,
            origin_us: 0,
            x: 0.0,
            y: 0.0,
            heading: 0.0,
        }
    }

    fn reset(&mut self) {
        self.previous = None;
        self.origin_us = 0;
        self.x = 0.0;
        self.y = 0.0;
        self.heading = 0.0;
    }

    fn unavailable(&mut self, reason: Unavailable) -> MotionObservation {
        self.reset();
        MotionObservation::Unavailable(reason)
    }

    pub fn observe(&mut self, v: &Value) -> MotionObservation {
        let Ok((_, wheels)) = self.ingress.accept(v) else {
            return self.unavailable(Unavailable::RejectedFrame);
        };
        let epoch = v["stream_id"].as_str().expect("accepted epoch");
        if self.epoch.as_deref() != Some(epoch) {
            self.reset();
            self.epoch = Some(epoch.to_owned());
        }
        let current = match sample(v, wheels) {
            Ok(current) => current,
            Err(reason) => return self.unavailable(reason),
        };
        let Some(previous) = self.previous else {
            self.previous = Some(current);
            self.origin_us = current.time_us;
            return MotionObservation::Baseline {
                sample_us: current.time_us,
            };
        };
        if current.time_us == previous.time_us {
            return if current == previous {
                MotionObservation::NoNewSample
            } else {
                self.unavailable(Unavailable::ChangedRepeatedSample)
            };
        }
        let Some(dt_us) = current.time_us.checked_sub(previous.time_us) else {
            return self.unavailable(Unavailable::Gap);
        };
        if dt_us > MAX_INTERVAL_US {
            return self.unavailable(Unavailable::Gap);
        }
        // Each side must have emitted no more than ceil(rate * interval).
        // The ceiling permits one quantized pulse at a fractional interval
        // (unknown pulse phase). u128 keeps the comparison exact even for
        // the largest admitted signed counters and configured rate.
        let deltas: [i64; 2] = std::array::from_fn(|i| current.counts[i] - previous.counts[i]);
        for (i, delta) in deltas.iter().enumerate() {
            let maximum =
                (u128::from(self.max_steps_per_s[i].get()) * u128::from(dt_us)).div_ceil(1_000_000);
            if u128::from(delta.unsigned_abs()) > maximum {
                return self.unavailable(Unavailable::StepRateExceeded);
            }
        }
        let dt = dt_us as f64 * 1e-6;
        let delta_pitch = current.pitch_rad - previous.pitch_rad;
        // Exact signed delta before float conversion: counters are int53,
        // so their difference fits i64 even across opposite extremes.
        let arc: [f64; 2] = std::array::from_fn(|i| {
            current.radius_m[i] * (TAU * deltas[i] as f64 / current.pulses[i] as f64 + delta_pitch)
        });
        let distance = (arc[0] + arc[1]) / 2.0;
        let yaw = (arc[1] - arc[0]) / current.track_m;
        // A very large turn within an interval is outside the proposed
        // small-segment model; do not normalize it into a plausible pose.
        if yaw.abs() > std::f64::consts::FRAC_PI_2 {
            return self.unavailable(Unavailable::OutsideDomain);
        }
        // Constant-curvature SE(2) increment (sinc form, stable near zero).
        let half = yaw / 2.0;
        let sinc = if half.abs() < 1e-8 {
            1.0 - half * half / 6.0
        } else {
            half.sin() / half
        };
        let direction = self.heading + half;
        self.x += distance * sinc * direction.cos();
        self.y += distance * sinc * direction.sin();
        self.heading += yaw;
        self.previous = Some(current);
        let gyro = (previous.gyro_up_rad_s + current.gyro_up_rad_s) / 2.0;
        MotionObservation::Conditional(ConditionalMotion {
            origin_sample_us: self.origin_us,
            previous_sample_us: previous.time_us,
            sample_us: current.time_us,
            left_arc_m: arc[0],
            right_arc_m: arc[1],
            forward_m_s: distance / dt,
            wheel_yaw_rad_s: yaw / dt,
            gyro_up_rad_s: gyro,
            yaw_disagreement_rad_s: yaw / dt - gyro,
            x_m: self.x,
            y_m: self.y,
            relative_heading_rad: self.heading,
        })
    }
}
