import { type ClockReply, clockId, uint } from "./state";

// A recent HTTP round trip brackets the offset without wall clock synchronization.
// Units: ms on the browser and host monotonic clocks; the wire uses integer µs.
export const CLOCK_MAX_AGE_MS = 2500;
const MAX_RTT_MS = 1000;
const DRIFT = 0.001;
const QUANTIZATION_MS = 1;

export class HostTime {
    private anchor: { clockId: string; hostMs: number; t0: number; t1: number } | null = null;

    reset() { this.anchor = null; }

    observe(reply: ClockReply, t0: number, t1: number): boolean {
        if (!clockId(reply.clock_id) || !uint(reply.host_time_us) || !Number.isFinite(t0) || !Number.isFinite(t1) || t0 < 0 || t1 < t0 || t1 - t0 > MAX_RTT_MS) {
            return false;
        }
        if (this.anchor && (t0 < this.anchor.t0 || t1 < this.anchor.t1
            || (reply.clock_id === this.anchor.clockId && reply.host_time_us / 1000 < this.anchor.hostMs))) {
            this.reset();
            return false;
        }
        this.anchor = { clockId: reply.clock_id, hostMs: reply.host_time_us / 1000, t0, t1 };
        return true;
    }

    // Upper, not midpoint, age bound. Uncertain timing cannot imply freshness.
    upperAgeMs(clockId: string, publishedUs: number, now: number): number | null {
        const a = this.anchor;
        if (!a || a.clockId !== clockId || !Number.isFinite(now)
            || now < a.t1 || now - a.t1 > CLOCK_MAX_AGE_MS) return null;
        const upper = a.hostMs + (now - a.t0) + (now - a.t0) * DRIFT + QUANTIZATION_MS;
        const sincePublished = upper - publishedUs / 1000;
        if (sincePublished < 0) return null;
        return sincePublished;
    }
}
