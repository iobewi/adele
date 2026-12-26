import validateSchema from "../.build/state-validator.cjs";
import { MAX_STATE_BYTES, MAX_TIMED_BYTES, parseStrict } from "./lexical";

export type Vec = [number, number, number];
export type Attitude = {
    state: "uninitialized" | "initializing" | "valid" | "gyro_only" | "invalid";
    fault: string | null;
    sample_time_us: number | null;
    up_q30: Vec | null;
    upright_hemisphere: boolean | null;
    pitch_mdeg: number | null;
    pitch_rate_mdeg_s: number | null;
    corrected_gyro_mdeg_s: Vec | null;
    raw_score_q16: number;
    effective_score_q16: number;
    reference_ready: boolean;
    gyro_only_budget_available: boolean;
};
export type Measurement = { status: "available" | "missing" | "saturated" | "invalid"; value: Vec | null };
export type Acquisition = {
    sample_time_us: number;
    specific_force_ug: Measurement;
    angular_velocity_mdeg_s: Measurement;
};
export type Wheel = { emitted_steps: number; radius_um: number; steps_per_revolution: number };
export type Wheels = { sample_time_us: number; left: Wheel; right: Wheel; track_width_um: number };
export type Frame = {
    version: 1;
    stream_id: string;
    sequence: number;
    source_kind: "simulated" | "real" | "replay";
    time_us: number;
    run_state: "running" | "paused" | "ended";
    end_reason: string | null;
    operation: { state: "unknown" | "disarmed" | "armed" | "inhibited"; stop_reason: string | null };
    attitude: Attitude;
    acquisition: Acquisition | null;
    wheels: Wheels | null;
};
export type TimedFrame = {
    transport_version: 1;
    clock_id: string;
    published_us: number;
    state: Frame;
};
export type ClockReply = { clock_id: string; host_time_us: number };
export function uint(x: unknown): x is number {
    return typeof x === "number" && Number.isSafeInteger(x) && x >= 0;
}
export function clockId(x: unknown): x is string {
    return typeof x === "string" && x.length >= 1 && x.length <= 128 && !/[^A-Za-z0-9_-]/.test(x);
}
function exactKeys(v: unknown, keys: string[]): v is Record<string, unknown> {
    return typeof v === "object" && v !== null && !Array.isArray(v)
        && Object.keys(v).length === keys.length && keys.every(k => Object.hasOwn(v, k));
}

export function decodeClock(text: string): ClockReply {
    const { value } = parseStrict(text, 512);
    if (!exactKeys(value, ["clock_id", "host_time_us"]) || !clockId(value.clock_id)
        || !uint(value.host_time_us)) throw Error("clock response");
    return { clock_id: value.clock_id, host_time_us: value.host_time_us };
}

export function validateState(v: unknown): Frame {
    if (!validateSchema(v)) throw Error("state schema");
    const f = v as Frame;
    if (/[^A-Za-z0-9_-]/.test(f.stream_id)) throw Error("stream id");
    const a = f.attitude;
    if (a.sample_time_us !== null) {
        if (a.sample_time_us > f.time_us) throw Error("future accepted sample");
        const [x, y, z] = a.up_q30!.map(q => q / 2 ** 30);
        if (Math.abs(Math.hypot(x, y, z) - 1) > 2e-8) throw Error("up norm");
        if (z !== 0 && a.upright_hemisphere !== (z > 0)) throw Error("hemisphere");
        const h = Math.hypot(y, z);
        const boundary = Math.sin(5 * Math.PI / 180);
        if ((h < boundary - 2e-8 && a.pitch_mdeg !== null)
            || (h > boundary + 2e-8 && a.pitch_mdeg === null)) throw Error("pitch singularity");
        if (a.pitch_mdeg !== null) {
            const [, wy, wz] = a.corrected_gyro_mdeg_s!;
            if (h === 0 || Math.abs(a.pitch_mdeg - Math.atan2(-x, h) * 180000 / Math.PI) > 2
                || Math.abs(a.pitch_rate_mdeg_s! - (wy * z - wz * y) / h) > 2) {
                throw Error("inconsistent pitch or rate");
            }
        }
    }
    if (a.effective_score_q16 > a.raw_score_q16
        || (a.state === "valid" && a.raw_score_q16 < 32768)
        || (a.state === "gyro_only" && a.effective_score_q16 !== 0)
        || (a.reference_ready && a.effective_score_q16 < 32768)) throw Error("score consistency");
    return f;
}

export function decodeState(text: string): Frame {
    return validateState(parseStrict(text, MAX_STATE_BYTES).value);
}

export function decodeTimed(text: string): TimedFrame {
    const { value, rootSpans } = parseStrict(text, MAX_TIMED_BYTES);
    if (!exactKeys(value, ["transport_version", "clock_id", "published_us", "state"])
        || value.transport_version !== 1 || !clockId(value.clock_id) || !uint(value.published_us)) {
        throw Error("timed transport envelope");
    }
    const [start, end] = rootSpans.get("state")!;
    if (new TextEncoder().encode(text.slice(start, end)).length > MAX_STATE_BYTES) throw Error("state size");
    return {
        transport_version: 1, clock_id: value.clock_id, published_us: value.published_us,
        state: validateState(value.state),
    };
}
