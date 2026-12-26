import { currentObservationContext } from "./observations";
import type { View } from "./receiver";
import type { Measurement, Wheels, Wheel } from "./state";

export const HISTORY_US = 60_000_000;
export const MAX_POINTS = 8192;
export type PlotPoint = { time: number; values: (number | null)[]; gap: boolean };
export type PlotName = "pitch" | "rate" | "accel" | "gyro" | "wheelRate" | "wheelAngle" | "score" | "delay";
export const plotNames: PlotName[] = ["pitch", "rate", "accel", "gyro", "wheelRate", "wheelAngle", "score", "delay"];

class Series {
    points: PlotPoint[] = [];
    private interrupted = true;
    private latest = -1;
    gap() { this.interrupted = true; }
    add(time: number, values: (number | null)[]) {
        if (time <= this.latest) return;
        const gap = this.interrupted || time - this.latest > 100_000;
        this.points.push({ time, values, gap });
        this.interrupted = false;
        this.latest = time;
        if (this.points.length > MAX_POINTS) this.points.shift();
    }
    trim(now: number) {
        while (this.points.length && this.points[0].time < now - HISTORY_US) this.points.shift();
    }
}

const freshSeries = () => Object.fromEntries(plotNames.map(name => [name, new Series()])) as Record<PlotName, Series>;
const vector = (m: Measurement, divisor: number) => m.status === "available" && m.value
    ? m.value.map(v => v / divisor) : [null, null, null];
const units = (v: number | null, divisor: number) => v === null ? null : v / divisor;
// Exact signed count differences before conversion to physical units.
function deltaSteps(from: Wheel, to: Wheel): number {
    return Number(BigInt(to.emitted_steps) - BigInt(from.emitted_steps));
}
function deltaRotation(from: Wheel, to: Wheel): number {
    return deltaSteps(from, to) * 2 * Math.PI / to.steps_per_revolution;
}

export class PlotHistory {
    epoch: string | null = null;
    now = 0;
    series = freshSeries();
    private wheelPrevious: Wheels | null = null;
    private wheelBase: Wheels | null = null;
    private wheelHigh = -1;

    private breakWheels() {
        this.series.wheelRate.gap(); this.series.wheelAngle.gap();
        this.wheelPrevious = this.wheelBase = null;
    }

    record(view: View) {
        const f = view.frame;
        if (!f) {
            for (const s of Object.values(this.series)) s.gap();
            this.breakWheels();
            return;
        }
        if (f.stream_id !== this.epoch) {
            this.epoch = f.stream_id; this.now = 0; this.series = freshSeries();
            this.breakWheels(); this.wheelHigh = -1;
        }
        this.now = f.time_us;
        const a = f.attitude;
        if (view.live && a.sample_time_us !== null) {
            this.series.pitch.add(a.sample_time_us, [units(a.pitch_mdeg, 1000)]);
            this.series.rate.add(a.sample_time_us, [units(a.pitch_rate_mdeg_s, 1000)]);
            this.series.score.add(a.sample_time_us, [a.raw_score_q16 / 65536 * 100, a.effective_score_q16 / 65536 * 100]);
        } else {
            this.series.pitch.gap(); this.series.rate.gap(); this.series.score.gap();
        }
        const current = currentObservationContext(view);
        const raw = f.acquisition;
        if (current && view.acquisition === "available" && raw) {
            for (const [name, measurement, divisor] of [
                ["accel", raw.specific_force_ug, 1e6], ["gyro", raw.angular_velocity_mdeg_s, 1000],
            ] as const) {
                if (measurement.status === "available") this.series[name].add(raw.sample_time_us, vector(measurement, divisor));
                else this.series[name].gap();
            }
        } else {
            this.series.accel.gap(); this.series.gyro.gap();
        }
        const w = f.wheels;
        if (current && view.wheels === "available" && w) {
            if (w.sample_time_us > this.wheelHigh) {
                const prev = this.wheelPrevious;
                const dt = prev ? (w.sample_time_us - prev.sample_time_us) / 1e6 : 0;
                if (!prev || dt > 0.1) this.breakWheels();
                else if (dt > 0) this.series.wheelRate.add(w.sample_time_us, [
                    deltaSteps(prev.left, w.left) / dt, deltaSteps(prev.right, w.right) / dt,
                ]);
                this.wheelBase ??= w;
                this.series.wheelAngle.add(w.sample_time_us, [
                    deltaRotation(this.wheelBase.left, w.left), deltaRotation(this.wheelBase.right, w.right),
                ]);
                this.wheelPrevious = w;
                this.wheelHigh = w.sample_time_us;
            }
        } else this.breakWheels();
        // Delay is a diagnostic: include over-limit values, but only for
        // accepted running progress, never a repeated stale cached frame.
        if (view.connected && !view.error && view.progressed && f.run_state === "running"
            && view.delayMs !== null && view.arrivalAgeMs !== null && view.arrivalAgeMs <= 500
            && view.progressAgeMs !== null && view.progressAgeMs <= 500) {
            this.series.delay.add(f.time_us, [view.delayMs]);
        } else this.series.delay.gap();
        for (const s of Object.values(this.series)) s.trim(this.now);
    }
}
