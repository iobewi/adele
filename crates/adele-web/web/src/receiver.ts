import { HostTime } from "./clock";
import { type Frame, type TimedFrame, type Wheels, type Motion, motionTimes, decodeTimed } from "./state";

export const SOURCE_MAX_AGE_US = 7000;
export const LIVENESS_MS = 500;
export const DISPLAY_MAX_DELAY_MS = 100;
export type Status = "disconnected" | "transport_stale" | "data_error" | "unavailable"
    | "source_frozen" | "inhibited" | "invalid" | "ended" | "paused"
    | "uninitialized" | "initializing" | "stale" | "awaiting_progress"
    | "clock_unavailable" | "transport_delayed" | "degraded" | "valid";
export type OptionalStatus = "unavailable" | "out_of_sequence" | "geometry_changed" | "stale" | "available";
type BlockStatus = { high: number | null; status: OptionalStatus };
const blankBlock = (): BlockStatus => ({ high: null, status: "unavailable" });

function equal(a: unknown, b: unknown): boolean {
    if (a === b) return true;
    if (typeof a !== "object" || typeof b !== "object" || a === null || b === null
        || Array.isArray(a) !== Array.isArray(b)) return false;
    const ka = Object.keys(a), kb = Object.keys(b);
    const aa = a as Record<string, unknown>, bb = b as Record<string, unknown>;
    return ka.length === kb.length && ka.every(k => Object.hasOwn(bb, k) && equal(aa[k], bb[k]));
}
function sameFields<T extends object>(a: T, b: T, keys: (keyof T)[]): boolean {
    return keys.every(k => equal(a[k], b[k]));
}
function optional(block: { sample_time_us: number } | null, time: number, prev: BlockStatus): BlockStatus {
    if (!block) return { high: prev.high, status: "unavailable" };
    const t = block.sample_time_us;
    if (t > time || (prev.high !== null && t < prev.high)) return { high: prev.high, status: "out_of_sequence" };
    return { high: t, status: time - t > SOURCE_MAX_AGE_US ? "stale" : "available" };
}
function geometry(w: Wheels): number[] {
    return [w.left.radius_um, w.left.steps_per_revolution, w.right.radius_um,
        w.right.steps_per_revolution, w.track_width_um];
}

export type View = {
    status: Status;
    live: boolean;
    connected: boolean;
    frame: Frame | null;
    error: string | null;
    sourceAgeUs: number | null;
    delayMs: number | null;
    arrivalAgeMs: number | null;
    progressAgeMs: number | null;
    acquisition: OptionalStatus;
    wheels: OptionalStatus;
    progressed: boolean;
    motion?: Motion;
};

export class Receiver {
    readonly clock = new HostTime();
    constructor(private readonly version: 1 | 2 = 1) {}
    private highestSegment: number | null = null;
    private connected = false;
    private openedAt = 0;
    private packet: TimedFrame | null = null;
    private lastArrival: number | null = null;
    private lastProgress: number | null = null;
    private progressed = false;
    private error: string | null = null;
    private retired = new Set<string>();
    private raw = blankBlock();
    private wheel = blankBlock();
    private wheelGeometry: number[] | null = null;
    private wheelSuspended = false;

    open(now: number) {
        this.connected = true;
        this.openedAt = now;
        this.packet = null;
        this.lastArrival = null;
        this.lastProgress = null;
        this.progressed = false;
        this.error = null;
        this.retired.clear();
        this.raw = blankBlock();
        this.wheel = blankBlock();
        this.wheelGeometry = null;
        this.wheelSuspended = false;
        this.highestSegment = null;
        this.clock.reset();
    }

    close() {
        this.connected = false;
        this.clock.reset();
    }

    reject(reason: string) {
        if (this.connected) this.error = reason;
    }

    // Only accepted envelopes can mutate timers, epoch and optional baselines.
    receive(text: unknown, now: number): boolean {
        if (!this.connected) return false;
        try {
            if (typeof text !== "string") throw Error("non-text message");
            if (!Number.isFinite(now) || now < (this.lastArrival ?? this.openedAt)) throw Error("arrival clock");
            const next = decodeTimed(text, this.version);
            const f = next.state;
            const prev = this.packet?.state;
            const newEpoch = !prev || f.stream_id !== prev.stream_id;
            if (this.packet && (next.clock_id !== this.packet.clock_id
                || next.published_us < this.packet.published_us)) throw Error("host clock order");
            if (this.retired.has(f.stream_id)) throw Error("retired epoch");
            if (newEpoch && f.sequence !== 0) throw Error("initial sequence");
            if (newEpoch && prev && this.retired.size >= 4096) throw Error("epoch budget");
            if (!newEpoch && prev) {
                if (f.source_kind !== prev.source_kind || f.sequence <= prev.sequence || f.time_us < prev.time_us
                    || (prev.run_state === "ended" && f.run_state !== "ended")) throw Error("stream order");
                if (prev.run_state === "ended"
                    && !sameFields(f, prev, ["time_us", "end_reason", "attitude", "operation", "acquisition", "wheels"])) {
                    throw Error("changed terminal state");
                }
                const oldTime = prev.attitude.sample_time_us, newTime = f.attitude.sample_time_us;
                if (oldTime !== null && (newTime === null || newTime < oldTime)) throw Error("accepted sample regression");
                if (oldTime !== null && oldTime === newTime
                    && !sameFields(f.attitude, prev.attitude, ["up_q30", "upright_hemisphere", "pitch_mdeg",
                        "pitch_rate_mdeg_s", "corrected_gyro_mdeg_s", "raw_score_q16", "effective_score_q16"])) {
                    throw Error("changed accepted projection");
                }
            }

            const m = next.motion, oldMotion = this.packet?.motion;
            if (!newEpoch && m && oldMotion) {
                if (!equal(m.max_steps_per_s, oldMotion.max_steps_per_s)) throw Error("motion configuration changed");
                if (prev?.run_state === "ended" && !equal(m,oldMotion)) throw Error("changed terminal motion");
                if (m.status !== "unavailable") {
                    if (this.highestSegment !== null && m.segment_id < this.highestSegment) throw Error("motion segment regression");
                    if (oldMotion.status !== "unavailable" && m.segment_id === oldMotion.segment_id) {
                        const [w,a] = motionTimes(m), [ow,oa] = motionTimes(oldMotion);
                        if (m.origin_wheel_us !== oldMotion.origin_wheel_us || m.origin_attitude_us !== oldMotion.origin_attitude_us
                            || w < ow || a < oa || ((w === ow || a === oa) && !equal(m,oldMotion))) throw Error("motion order");
                    } else if (oldMotion.status === "unavailable" && f.source_kind !== "replay"
                        && this.highestSegment !== null && m.segment_id <= this.highestSegment) throw Error("motion segment reused");
                }
            }

            // Commit only after all rejecting checks above.
            if (newEpoch) {
                if (prev) this.retired.add(prev.stream_id);
                this.raw = blankBlock();
                this.wheel = blankBlock();
                this.wheelGeometry = null;
                this.wheelSuspended = false;
                this.highestSegment = null;
                this.progressed = false;
                this.lastProgress = f.run_state === "running" ? now : null;
            } else if (f.run_state === "running" && prev) {
                if (prev.run_state !== "running") {
                    this.progressed = f.time_us > prev.time_us;
                    this.lastProgress = now;
                } else if (f.time_us > prev.time_us) {
                    this.progressed = true;
                    this.lastProgress = now;
                }
            } else {
                this.progressed = false;
                this.lastProgress = null;
            }
            this.raw = optional(f.acquisition, f.time_us, this.raw);
            this.wheel = optional(f.wheels, f.time_us, this.wheel);
            if (f.wheels && this.wheel.status !== "out_of_sequence") {
                const g = geometry(f.wheels);
                if (this.wheelGeometry && !equal(this.wheelGeometry, g)) this.wheelSuspended = true;
                this.wheelGeometry = g;
            }
            if (this.wheelSuspended && f.wheels) this.wheel.status = "geometry_changed";
            if (m && m.status !== "unavailable") this.highestSegment = m.segment_id;
            this.packet = next;
            this.lastArrival = now;
            this.error = null;
            return true;
        } catch (e) {
            this.error = e instanceof Error ? e.message : "invalid message";
            return false;
        }
    }

    view(now: number): View {
        const f = this.packet?.state ?? null;
        const a = f?.attitude;
        const sourceAge = a && a.sample_time_us !== null ? f!.time_us - a.sample_time_us : null;
        const delay = this.packet ? this.clock.upperAgeMs(this.packet.clock_id, this.packet.published_us, now) : null;
        const arrival = this.lastArrival === null ? null : now - this.lastArrival;
        const progress = this.lastProgress === null ? null : now - this.lastProgress;
        let status: Status;
        if (!this.connected) status = "disconnected";
        else if (now - (this.lastArrival ?? this.openedAt) > LIVENESS_MS) status = "transport_stale";
        else if (this.error !== null) status = "data_error";
        else if (!f || !a) status = "unavailable";
        else if (f.run_state === "running" && progress !== null && progress > LIVENESS_MS) status = "source_frozen";
        else if (f.operation.state === "inhibited") status = "inhibited";
        else if (a.state === "invalid") status = "invalid";
        else if (f.run_state === "ended") status = "ended";
        else if (f.run_state === "paused") status = "paused";
        else if (a.state === "uninitialized" || a.state === "initializing") status = a.state;
        else if (sourceAge === null || sourceAge > SOURCE_MAX_AGE_US) status = "stale";
        else if (!this.progressed) status = "awaiting_progress";
        else if (delay === null) status = "clock_unavailable";
        else if (delay > DISPLAY_MAX_DELAY_MS) status = "transport_delayed";
        else status = a.state === "gyro_only" ? "degraded" : "valid";
        return {
            status, live: status === "valid" || status === "degraded", connected: this.connected,
            frame: f, error: this.error, sourceAgeUs: sourceAge, delayMs: delay,
            arrivalAgeMs: arrival, progressAgeMs: progress,
            acquisition: this.raw.status, wheels: this.wheel.status, progressed: this.progressed,
            ...(this.packet?.motion ? {motion: this.packet.motion} : {}),
        };
    }
}
