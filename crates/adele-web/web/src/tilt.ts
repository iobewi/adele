import type { View } from "./receiver";

export type Rotation = [number, number, number, number];

// Body X forward, Y left, Z up -> scene X forward, Y up, Z right.
// Compute the shortest rotation carrying the body-up direction to scene up.
// atan2 is stable even one Q30 unit away from the antipode.
export function tiltRotation(up: readonly number[]): Rotation | null {
    if (up.length !== 3 || !up.every(Number.isFinite)) return null;
    const [x, y, z] = up.map(v => v / 2 ** 30);
    const norm = Math.hypot(x, y, z);
    if (norm === 0 || Math.abs(norm - 1) > 2e-8) return null;
    const horizontal = Math.hypot(x, y);
    if (horizontal === 0) return z < 0 ? [1, 0, 0, 0] : [0, 0, 0, 1];
    const half = Math.atan2(horizontal, z) / 2;
    const s = Math.sin(half);
    return [y / horizontal * s, 0, x / horizontal * s, Math.cos(half)];
}

export type TiltPose = { rotation: Rotation; sampleTimeUs: number };
export class TiltDisplay {
    private epoch: string | null = null;
    pose: TiltPose | null = null;
    live = false;

    update(view: View) {
        const f = view.frame;
        if ((f?.stream_id ?? null) !== this.epoch) {
            this.epoch = f?.stream_id ?? null;
            this.pose = null;
        }
        this.live = false;
        const a = f?.attitude;
        if (!view.live || !a || a.sample_time_us === null || a.up_q30 === null) return;
        const rotation = tiltRotation(a.up_q30);
        if (!rotation) return;
        this.live = true;
        if (this.pose?.sampleTimeUs !== a.sample_time_us) {
            this.pose = { rotation, sampleTimeUs: a.sample_time_us };
        }
    }
}
