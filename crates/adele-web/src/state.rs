//! Common v1 state projection and ingress validation.
use attitude_estimator::{EstimatorFault, EstimatorState, Measurement};
use balance_control::EstimatedFault;
use balance_sim::control_adapter::{CommittedObservation, Fault};
use serde::de::{self, MapAccess, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer};
use serde_json::{json, Map, Value};
use std::fmt;
use std::sync::OnceLock;

pub const MAX_MESSAGE: usize = 16 * 1024;
const MAX_SAFE: i64 = 9_007_199_254_740_991;

fn state_name(state: EstimatorState) -> &'static str {
    match state {
        EstimatorState::Uninitialized => "uninitialized",
        EstimatorState::Initializing => "initializing",
        EstimatorState::Valid => "valid",
        EstimatorState::GyroOnly => "gyro_only",
        EstimatorState::Invalid => "invalid",
    }
}

fn estimator_fault(fault: EstimatorFault) -> &'static str {
    match fault {
        EstimatorFault::ClockRegression => "clock_regression",
        EstimatorFault::GapTooLong => "gap_too_long",
        EstimatorFault::ExceptionalGapUnqualified => "exceptional_gap_unqualified",
        EstimatorFault::GyroUnavailable(_) => "gyro_unavailable",
        EstimatorFault::Prediction(_) => "prediction",
        EstimatorFault::Fusion(_) => "fusion",
        EstimatorFault::GyroOnlyTimeout => "gyro_only_timeout",
        EstimatorFault::GyroOnlyErrorBudget => "gyro_only_error_budget",
        EstimatorFault::CalibrationChanged => "calibration_changed",
    }
}

fn stop_reason(fault: Fault) -> &'static str {
    match fault {
        Fault::Watchdog => "watchdog",
        Fault::ExternalInhibit => "external_inhibit",
        Fault::Production(EstimatedFault::EstimatorDeadline) => "estimator_deadline",
        Fault::Production(EstimatedFault::ControlDeadline) => "control_deadline",
        Fault::Production(EstimatedFault::Estimator(_)) => "estimator_fault",
        Fault::Production(_) => "control_fault",
        _ => "adapter_fault",
    }
}

fn measurement<T>(value: Measurement<T>, convert: impl FnOnce(T) -> [i32; 3]) -> Value {
    match value {
        Measurement::Available(v) => json!({"status":"available","value":convert(v)}),
        Measurement::Missing => json!({"status":"missing","value":null}),
        Measurement::Saturated => json!({"status":"saturated","value":null}),
        Measurement::Invalid => json!({"status":"invalid","value":null}),
    }
}

/// Projection accepts only the passive boundary type, never Trial or State.
/// F6 exposes its actual common-mode STEP accumulator, not rotor truth.
pub fn project(observed: CommittedObservation) -> Value {
    let a = observed.attitude;
    let pair = a.pitch_and_rate.and_then(Result::ok);
    let operation = if observed.fault.is_some() {
        "inhibited"
    } else if observed.armed {
        "armed"
    } else {
        "disarmed"
    };
    json!({
        "version":1,"stream_id":"producer","sequence":0,
        "source_kind":"simulated","time_us":observed.time_ns / 1000,
        "run_state":if observed.ended {"ended"} else {"running"},
        "end_reason":if observed.ended {
            Some(if observed.fault.is_some() {"protection"} else {"completed"})
        } else {None},
        "operation":{"state":operation,"stop_reason":observed.fault.map(stop_reason)},
        "attitude":{
            "state":state_name(a.state),"fault":a.fault.map(estimator_fault),
            "sample_time_us":a.sample_time.map(|t|t.us()),
            "up_q30":a.up_q30,"upright_hemisphere":a.upright_hemisphere,
            "pitch_mdeg":pair.map(|p|p.0),"pitch_rate_mdeg_s":pair.map(|p|p.1),
            "corrected_gyro_mdeg_s":a.corrected_gyro_mdeg_s,
            "raw_score_q16":a.raw_score_q16,"effective_score_q16":a.effective_score_q16,
            "reference_ready":a.reference_ready,
            "gyro_only_budget_available":a.gyro_only_budget_available
        },
        "acquisition":observed.acquisition.map(|s|json!({
            "sample_time_us":s.sample_time.us(),
            "specific_force_ug":measurement(s.specific_force, |v|v.ug()),
            "angular_velocity_mdeg_s":measurement(s.angular_velocity, |v|v.mdeg_s())
        })),
        "wheels":observed.wheels.map(|w| {
            let side = json!({"emitted_steps":w.emitted_steps,"radius_um":w.radius_um,
                "steps_per_revolution":w.steps_per_revolution});
            json!({"sample_time_us":w.sample_time_us,"left":side,"right":side,
                "track_width_um":w.track_width_um})
        })
    })
}

fn check_numbers(input: &str) -> Result<(), &'static str> {
    let bytes = input.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'"' => {
                i += 1;
                while i < bytes.len() && bytes[i] != b'"' {
                    if bytes[i] == b'\\' {
                        i += 1;
                    }
                    i += 1;
                }
                i += 1;
            }
            b'-' | b'0'..=b'9' => {
                let start = i;
                i += 1;
                while i < bytes.len() && (bytes[i].is_ascii_digit() || b".eE+-".contains(&bytes[i]))
                {
                    i += 1;
                }
                let token = &input[start..i];
                let digits = token.strip_prefix('-').unwrap_or(token);
                if token == "-0" || (digits.len() > 1 && digits.starts_with('0')) {
                    return Err("noncanonical number");
                }
                let n = token.parse::<i64>().map_err(|_| "noninteger number")?;
                if !(-MAX_SAFE..=MAX_SAFE).contains(&n) {
                    return Err("unsafe integer");
                }
            }
            _ => i += 1,
        }
    }
    Ok(())
}

struct Unique(Value);

impl<'de> Deserialize<'de> for Unique {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct UniqueVisitor;
        impl<'de> Visitor<'de> for UniqueVisitor {
            type Value = Unique;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("JSON without duplicate keys or noninteger numbers")
            }

            fn visit_bool<E: de::Error>(self, v: bool) -> Result<Unique, E> {
                Ok(Unique(json!(v)))
            }

            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Unique, E> {
                Ok(Unique(json!(v)))
            }

            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Unique, E> {
                Ok(Unique(json!(v)))
            }

            fn visit_f64<E: de::Error>(self, _: f64) -> Result<Unique, E> {
                Err(E::custom("noninteger number"))
            }

            fn visit_str<E: de::Error>(self, v: &str) -> Result<Unique, E> {
                Ok(Unique(json!(v)))
            }

            fn visit_unit<E: de::Error>(self) -> Result<Unique, E> {
                Ok(Unique(Value::Null))
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut a: A) -> Result<Unique, A::Error> {
                let mut values = Vec::new();
                while let Some(Unique(v)) = a.next_element()? {
                    values.push(v);
                }
                Ok(Unique(Value::Array(values)))
            }

            fn visit_map<A: MapAccess<'de>>(self, mut a: A) -> Result<Unique, A::Error> {
                let mut values = Map::new();
                while let Some((key, Unique(v))) = a.next_entry::<String, Unique>()? {
                    if values.insert(key, v).is_some() {
                        return Err(de::Error::custom("duplicate key"));
                    }
                }
                Ok(Unique(Value::Object(values)))
            }
        }
        d.deserialize_any(UniqueVisitor)
    }
}

static VALIDATOR: OnceLock<jsonschema::Validator> = OnceLock::new();

fn schema() -> &'static jsonschema::Validator {
    VALIDATOR.get_or_init(|| {
        let v: Value = serde_json::from_str(include_str!("../../../docs/gui-state-v1.schema.json"))
            .expect("bundled schema JSON");
        jsonschema::validator_for(&v).expect("bundled v1 schema")
    })
}

/// Compile the frozen schema before accepting or publishing telemetry.
pub fn prepare_schema() {
    let _ = schema();
}

fn vector(v: &Value) -> [f64; 3] {
    std::array::from_fn(|i| v[i].as_i64().expect("validated vector") as f64)
}

pub(crate) fn integer_values(v: &Value) -> bool {
    match v {
        Value::Number(n) => n
            .as_i64()
            .is_some_and(|x| (-MAX_SAFE..=MAX_SAFE).contains(&x)),
        Value::Array(a) => a.iter().all(integer_values),
        Value::Object(o) => o.values().all(integer_values),
        _ => true,
    }
}

/// Uses the normative schema and the numerical consistency checks; it does
/// not replace any estimate with a floating point calculation.
pub fn validate(v: &Value) -> Result<(), &'static str> {
    if !integer_values(v) || !schema().is_valid(v) {
        return Err("schema");
    }
    let a = &v["attitude"];
    if let Some(t) = a["sample_time_us"].as_u64() {
        if t > v["time_us"].as_u64().expect("validated clock") {
            return Err("future accepted sample");
        }
        let [x, y, z] = vector(&a["up_q30"]).map(|n| n / f64::from(1 << 30));
        if (x.hypot(y).hypot(z) - 1.0).abs() > 2e-8 {
            return Err("up norm");
        }
        if z != 0.0 && a["upright_hemisphere"].as_bool() != Some(z > 0.0) {
            return Err("hemisphere");
        }
        let h = y.hypot(z);
        let boundary = 5_f64.to_radians().sin();
        let pitch = a["pitch_mdeg"].as_i64();
        if (h < boundary - 2e-8 && pitch.is_some()) || (h > boundary + 2e-8 && pitch.is_none()) {
            return Err("pitch singularity");
        }
        if let Some(p) = pitch {
            let [_, wy, wz] = vector(&a["corrected_gyro_mdeg_s"]);
            let rate = a["pitch_rate_mdeg_s"].as_i64().expect("paired rate") as f64;
            if h == 0.0
                || (p as f64 - (-x).atan2(h).to_degrees() * 1000.0).abs() > 2.0
                || (rate - (wy * z - wz * y) / h).abs() > 2.0
            {
                return Err("inconsistent pitch or rate");
            }
        }
    }
    let raw = a["raw_score_q16"].as_u64().expect("raw score");
    let effective = a["effective_score_q16"].as_u64().expect("effective score");
    if effective > raw
        || (a["state"] == "valid" && raw < 32768)
        || (a["state"] == "gyro_only" && effective != 0)
        || (a["reference_ready"] == true && effective < 32768)
    {
        return Err("score consistency");
    }
    Ok(())
}

/// Decode the trusted local ingress format before conversion to numeric types.
pub fn decode(input: &str) -> Result<Value, &'static str> {
    if input.len() > MAX_MESSAGE {
        return Err("message size");
    }
    check_numbers(input)?;
    let Unique(v) = serde_json::from_str(input).map_err(|_| "JSON lexical gate")?;
    validate(&v)?;
    Ok(v)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OptionalStatus {
    Absent,
    Available,
    OutOfSequence,
    GeometryChanged,
}

#[derive(Default)]
pub struct Ingress {
    previous: Option<Value>,
    retired: std::collections::BTreeSet<String>,
    raw_high: Option<u64>,
    wheel_high: Option<u64>,
    geometry: Option<Value>,
    wheel_suspended: bool,
}

fn time_status(block: &Value, time: u64, high: &mut Option<u64>) -> OptionalStatus {
    let Some(t) = block["sample_time_us"].as_u64() else {
        return OptionalStatus::Absent;
    };
    if t > time || high.is_some_and(|h| t < h) {
        return OptionalStatus::OutOfSequence;
    }
    *high = Some(t);
    OptionalStatus::Available
}

impl Ingress {
    /// Last accepted producer state, without changing its source clock.
    pub(crate) fn current(&self) -> Option<&Value> {
        self.previous.as_ref()
    }

    /// Returns optional block status separately; a late delivered sample
    /// never rejects a valid core fault. Call before broadcasting.
    pub fn accept(&mut self, v: &Value) -> Result<(OptionalStatus, OptionalStatus), &'static str> {
        validate(v)?;
        let time = v["time_us"].as_u64().expect("source time");
        let id = v["stream_id"].as_str().expect("epoch");
        if self.retired.contains(id) {
            return Err("retired epoch");
        }
        if self
            .previous
            .as_ref()
            .is_none_or(|old| old["stream_id"] != v["stream_id"])
            && v["sequence"] != 0
        {
            return Err("initial sequence");
        }
        if let Some(old) = &self.previous {
            if old["stream_id"] == v["stream_id"] {
                if old["source_kind"] != v["source_kind"]
                    || old["sequence"].as_u64() >= v["sequence"].as_u64()
                    || old["time_us"].as_u64() > Some(time)
                    || (old["run_state"] == "ended" && v["run_state"] != "ended")
                {
                    return Err("stream order");
                }
                if old["run_state"] == "ended" {
                    for key in [
                        "time_us",
                        "end_reason",
                        "attitude",
                        "operation",
                        "acquisition",
                        "wheels",
                    ] {
                        if old[key] != v[key] {
                            return Err("changed terminal state");
                        }
                    }
                }
                let old_t = old["attitude"]["sample_time_us"].as_u64();
                let new_t = v["attitude"]["sample_time_us"].as_u64();
                if old_t > new_t {
                    return Err("accepted sample regression");
                }
                if old_t.is_some() && old_t == new_t {
                    for k in [
                        "up_q30",
                        "upright_hemisphere",
                        "pitch_mdeg",
                        "pitch_rate_mdeg_s",
                        "corrected_gyro_mdeg_s",
                        "raw_score_q16",
                        "effective_score_q16",
                    ] {
                        if old["attitude"][k] != v["attitude"][k] {
                            return Err("changed accepted projection");
                        }
                    }
                }
            } else {
                if self.retired.len() >= 4096 {
                    return Err("epoch budget");
                }
                self.retired
                    .insert(old["stream_id"].as_str().expect("epoch").into());
                self.raw_high = None;
                self.wheel_high = None;
                self.geometry = None;
                self.wheel_suspended = false;
            }
        }
        let raw = time_status(&v["acquisition"], time, &mut self.raw_high);
        let w = &v["wheels"];
        let mut wheels = time_status(w, time, &mut self.wheel_high);
        if !w.is_null() && wheels == OptionalStatus::Available {
            let geometry = json!([
                w["left"]["radius_um"],
                w["left"]["steps_per_revolution"],
                w["right"]["radius_um"],
                w["right"]["steps_per_revolution"],
                w["track_width_um"]
            ]);
            if self.geometry.as_ref().is_some_and(|g| *g != geometry) {
                self.wheel_suspended = true;
            }
            self.geometry = Some(geometry);
        }
        if self.wheel_suspended && !w.is_null() {
            wheels = OptionalStatus::GeometryChanged;
        }
        self.previous = Some(v.clone());
        Ok((raw, wheels))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn hub_prepares_schema_before_first_frame() {
        let _hub = crate::transport::Hub::default();
        assert!(super::VALIDATOR.get().is_some());
    }
}
