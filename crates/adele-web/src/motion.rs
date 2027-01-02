//! Version 2 motion snapshots. No integration in the browser or actuator path.
use crate::motion_preview::{MotionObservation, MotionPreview, Unavailable, RATE_WINDOW_US};
use serde_json::{json, Value};
use std::num::NonZeroU64;
use std::sync::OnceLock;

const SAFE: u64 = 9_007_199_254_740_991;

fn reason(r: Unavailable) -> &'static str {
    match r {
        Unavailable::RejectedFrame => unreachable!("rejected frames are not published"),
        Unavailable::NotRunning => "not_running",
        Unavailable::Inhibited => "inhibited",
        Unavailable::NotArmed => "not_armed",
        Unavailable::WheelsUnavailable => "wheels_unavailable",
        Unavailable::AttitudeUnavailable => "attitude_unavailable",
        Unavailable::ConfigurationMissing => "configuration_missing",
        Unavailable::NotCoincident => "skew_exceeded",
        Unavailable::Stale => "stale",
        Unavailable::NonPlanar => "non_planar",
        Unavailable::ChangedRepeatedSample => "changed_repeated_sample",
        Unavailable::Gap => "gap",
        Unavailable::StepRateExceeded => "step_rate_exceeded",
        Unavailable::OutsideDomain => "outside_domain",
    }
}

fn unavailable(why: Unavailable, rates: &Value) -> Value {
    json!({"status":"unavailable","reason":reason(why),"segment_id":null,"max_steps_per_s":rates})
}

fn rounded(value: f64, scale: f64) -> Option<i64> {
    let n = (value * scale).round();
    (n.is_finite() && n.abs() <= SAFE as f64).then_some(n as i64)
}

/// Only the producer advances this state. Publications may skip intermediate
/// snapshots without losing the accumulated coordinates or refreshing time.
pub struct MotionProducer {
    preview: MotionPreview,
    rates: Value,
    epoch: Option<String>,
    next_segment: u64,
    latest: Value,
}

impl MotionProducer {
    pub fn new(rates: Option<[NonZeroU64; 2]>) -> Result<Self, &'static str> {
        if rates.is_some_and(|r| r.iter().any(|n| n.get() > SAFE)) {
            return Err("unsafe rate configuration");
        }
        let rates_json = rates.map_or(
            Value::Null,
            |r| json!({"left":r[0].get(),"right":r[1].get()}),
        );
        Ok(Self {
            preview: MotionPreview::configured(rates),
            latest: unavailable(Unavailable::ConfigurationMissing, &rates_json),
            rates: rates_json,
            epoch: None,
            next_segment: 0,
        })
    }

    pub fn observe(&mut self, frame: &Value) -> Result<Value, &'static str> {
        let observation = self.preview.observe(frame);
        if observation == MotionObservation::Unavailable(Unavailable::RejectedFrame) {
            self.latest = unavailable(Unavailable::OutsideDomain, &self.rates);
            return Err("motion core rejected");
        }
        let epoch = frame["stream_id"].as_str().ok_or("epoch")?;
        if self.epoch.as_deref() != Some(epoch) {
            self.epoch = Some(epoch.into());
            self.next_segment = 0;
        }
        self.latest = match observation {
            MotionObservation::Unavailable(r) => unavailable(r, &self.rates),
            MotionObservation::NoNewSample => self.latest.clone(),
            MotionObservation::Baseline { sample_us } => {
                if self.next_segment > SAFE {
                    return Err("segment id exhausted; new epoch required");
                }
                let id = self.next_segment;
                self.next_segment += 1;
                json!({"status":"baseline","segment_id":id,"max_steps_per_s":self.rates,
                    "origin_wheel_us":sample_us,"origin_attitude_us":frame["attitude"]["sample_time_us"]})
            }
            MotionObservation::Conditional(m) => {
                let quantized = [
                    rounded(m.left_arc_m, 1e6),
                    rounded(m.right_arc_m, 1e6),
                    rounded(m.forward_m_s, 1e6),
                    rounded(m.wheel_yaw_rad_s.to_degrees(), 1000.0),
                    rounded(m.gyro_up_rad_s.to_degrees(), 1000.0),
                    rounded(m.x_m, 1e6),
                    rounded(m.y_m, 1e6),
                    rounded(m.relative_heading_rad.to_degrees(), 1000.0),
                ];
                if let [Some(l), Some(r), Some(v), Some(yaw), Some(gyro), Some(x), Some(y), Some(heading)] =
                    quantized
                {
                    json!({"status":"conditional","segment_id":self.latest["segment_id"],
                        "max_steps_per_s":self.rates,"origin_wheel_us":m.origin_sample_us,
                        "origin_attitude_us":m.origin_attitude_us,"previous_wheel_us":m.previous_sample_us,
                        "previous_attitude_us":m.previous_attitude_us,"sample_wheel_us":m.sample_us,
                        "sample_attitude_us":m.attitude_us,"rate_start_wheel_us":m.rate_start_us,
                        "rate_start_attitude_us":m.rate_start_attitude_us,"left_arc_um":l,"right_arc_um":r,
                        "forward_um_s":v,"wheel_yaw_mdeg_s":yaw,"gyro_up_mdeg_s":gyro,
                        "x_um":x,"y_um":y,"relative_heading_mdeg":heading,
                        "provenance":"conditional_step_attitude","uncertainty":"unbounded"})
                } else {
                    self.preview.clear_segment();
                    unavailable(Unavailable::OutsideDomain, &self.rates)
                }
            }
        };
        Ok(self.latest.clone())
    }
}

/// Backward-compatible v1 source: do not infer rates from commands or
/// counter differences. A future real producer needs actual configuration.
pub fn unconfigured(frame: &Value, wheels: crate::state::OptionalStatus) -> Value {
    let r = if frame["run_state"] != "running" {
        Unavailable::NotRunning
    } else if frame["operation"]["state"] == "inhibited" {
        Unavailable::Inhibited
    } else if frame["operation"]["state"] != "armed" {
        Unavailable::NotArmed
    } else if wheels != crate::state::OptionalStatus::Available {
        Unavailable::WheelsUnavailable
    } else if frame["attitude"]["state"] != "valid" || frame["attitude"]["reference_ready"] != true
    {
        Unavailable::AttitudeUnavailable
    } else {
        Unavailable::ConfigurationMissing
    };
    unavailable(r, &Value::Null)
}

pub fn compose(mut frame: Value, motion: Value) -> Value {
    frame["version"] = json!(2);
    frame["motion"] = motion;
    frame
}

static SCHEMA: OnceLock<jsonschema::Validator> = OnceLock::new();
pub fn prepare_schema() {
    SCHEMA.get_or_init(|| {
        let value: Value =
            serde_json::from_str(include_str!("../../../docs/gui-state-v2.schema.json"))
                .expect("bundled v2 schema");
        jsonschema::validator_for(&value).expect("bundled v2 schema")
    });
}

/// Structural plus intra-frame motion chronology. The underlying v1 ingress
/// validates attitude and its independent optional chronology separately.
pub fn validate(frame: &Value) -> Result<(), &'static str> {
    prepare_schema();
    if !crate::state::integer_values(frame) || !SCHEMA.get().unwrap().is_valid(frame) {
        return Err("v2 schema");
    }
    let m = &frame["motion"];
    if m["status"] == "unavailable" {
        return Ok(());
    }
    if frame["run_state"] != "running"
        || frame["operation"]["state"] != "armed"
        || frame["attitude"]["state"] != "valid"
        || frame["attitude"]["reference_ready"] != true
        || frame["wheels"].is_null()
    {
        return Err("motion operation");
    }
    let now = frame["time_us"].as_u64().unwrap();
    let time = |key: &str| m[key].as_u64().unwrap();
    let valid_pair = |w: u64, a: u64| w <= now && a <= now && w.abs_diff(a) <= 1000;
    let ow = time("origin_wheel_us");
    let oa = time("origin_attitude_us");
    if !valid_pair(ow, oa) {
        return Err("motion origin");
    }
    let latest = if m["status"] == "conditional" {
        let pw = time("previous_wheel_us");
        let pa = time("previous_attitude_us");
        let w = time("sample_wheel_us");
        let a = time("sample_attitude_us");
        let rw = time("rate_start_wheel_us");
        let ra = time("rate_start_attitude_us");
        if !valid_pair(rw, ra)
            || rw < ow
            || ra < oa
            || rw > pw
            || ra > pa
            || (rw == ow) != (ra == oa)
            || (rw == pw) != (ra == pa)
            || w - rw > RATE_WINDOW_US + 99_999
            || (w - rw < RATE_WINDOW_US && (rw != ow || ra != oa))
        {
            return Err("rate window");
        }
        if !valid_pair(pw, pa)
            || !valid_pair(w, a)
            || ow > pw
            || oa > pa
            || pw >= w
            || pa >= a
            || w - pw > 100_000
            || a - pa > 100_000
        {
            return Err("motion interval");
        }
        (w, a)
    } else {
        (ow, oa)
    };
    if now - latest.0 > 100_000
        || now - latest.1 > 100_000
        || frame["wheels"]["sample_time_us"]
            .as_u64()
            .is_none_or(|t| t < latest.0 || t > now)
        || frame["attitude"]["sample_time_us"]
            .as_u64()
            .is_none_or(|t| t < latest.1 || t > now)
    {
        return Err("motion chronology");
    }
    Ok(())
}
