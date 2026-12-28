import { DISPLAY_MAX_DELAY_MS, LIVENESS_MS, type OptionalStatus, type View } from "./receiver";
import type { Measurement } from "./state";

// Optional observations have their own validity; estimator validity is not
// evidence of raw measurement validity (nor a prerequisite for it).
export function currentObservationContext(view: View): boolean {
    const f = view.frame;
    const within = (value: number | null, limit: number) => value !== null && value >= 0 && value <= limit;
    return view.connected && view.error === null && f?.run_state === "running"
        && view.progressed && within(view.arrivalAgeMs, LIVENESS_MS)
        && within(view.progressAgeMs, LIVENESS_MS) && within(view.delayMs, DISPLAY_MAX_DELAY_MS);
}

export function describeObservations(view: View) {
    const f = view.frame;
    const current = currentObservationContext(view);
    const provenance = (status: OptionalStatus) => {
        switch (status) {
            case "available": return current ? "Current" : "Historical";
            case "out_of_sequence": return "Unusable · out of sequence";
            case "geometry_changed": return "Unusable · geometry changed";
            case "stale": return "Unusable · stale at source";
            case "unavailable": return "Unavailable";
        }
    };
    const raw = f?.acquisition, wheels = f?.wheels;
    const rawProvenance = provenance(view.acquisition);
    const measurement = (m: Measurement | undefined) => {
        if (!m) return "Unavailable";
        return rawProvenance + " · " + m.status;
    };
    const timestamp = (t: number | undefined) => {
        if (t === undefined || !f) return "—";
        const age = f.time_us - t;
        return (t / 1000).toFixed(3) + " ms · age at capture "
            + (age < 0 ? "unknown (future sample)" : (age / 1000).toFixed(3) + " ms");
    };
    const axes = (m: Measurement | undefined, divisor: number) => {
        if (view.acquisition !== "available" || m?.status !== "available" || m.value === null)
            return "—";
        return m.value.map((value, i) => ["X", "Y", "Z"][i] + " " + (value / divisor).toFixed(3)).join(" · ");
    };
    const usableWheels = view.wheels === "available" ? wheels : null;
    const wheel = (side: "left" | "right") => {
        const w = usableWheels?.[side];
        return w ? String(w.emitted_steps) + " STEP · r " + String(w.radius_um / 1000)
            + " mm · " + String(w.steps_per_revolution) + " STEP/rev" : "—";
    };
    const count = raw ? [raw.specific_force_ug, raw.angular_velocity_mdeg_s]
        .filter(m => m.status === "available").length : 0;
    return {
        raw: raw ? rawProvenance + " · " + count + "/2 measurements reported available" : "Unavailable",
        accel: measurement(raw?.specific_force_ug),
        gyro: measurement(raw?.angular_velocity_mdeg_s),
        rawTime: timestamp(raw?.sample_time_us),
        wheels: provenance(view.wheels),
        wheelsTime: timestamp(wheels?.sample_time_us),
        accelValues: axes(raw?.specific_force_ug, 1_000_000),
        gyroValues: axes(raw?.angular_velocity_mdeg_s, 1000),
        wheelLeft: wheel("left"),
        wheelRight: wheel("right"),
        wheelTrack: usableWheels ? String(usableWheels.track_width_um / 1000) + " mm" : "—",

    };
}
