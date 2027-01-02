import { Pilot } from "./pilot";
import { Receiver, type View } from "./receiver";
import { decodeClock } from "./state";
import { describeObservations } from "./observations";
import { shouldReconnect } from "./reconnect";
import { initAttitude, updateAttitude, renderAttitude } from "./attitude-view";
import { initDashboard, updateDashboard } from "./dashboard";
import { updateMotion } from "./motion-view";

const version = new URLSearchParams(location.search).get("protocol") === "v1" ? 1 : 2;
const receiver = new Receiver(version);
const protocol = version === 1 ? "adele-timed-v1" : "adele-timed-v2";
let socket: WebSocket | null = null;
let generation = 0;
let synchronizing = false;
let reconnectTimer: number | undefined;
const byId = (id: string) => document.getElementById(id)!;
const set = (id: string, value: string) => {
    const element = byId(id);
    if (element.textContent !== value) element.textContent = value;
};
const tone = (id: string, value: string) => {
    const element = byId(id);
    if (element.dataset.tone !== value) element.dataset.tone = value;
};
const ms = (value: number | null) => value === null ? "—" : value.toFixed(1) + " ms";
const dt = (value: number | null | undefined) => value == null ? "—" : (value / 1000).toFixed(3) + " ms";
const angle = (value: number | null | undefined) => value == null ? "—" : (value / 1000).toFixed(3);
const text = (value: string | null | undefined) => value == null ? "—" : value.replaceAll("_", " ");
const yesNo = (value: boolean | undefined) => value === undefined ? "—" : value ? "Yes" : "No";
const notices: Record<View["status"], string> = {
    disconnected: "Connection closed. Retained values are historical.",
    transport_stale: "No valid envelope for more than 500 ms.",
    data_error: "Rejected telemetry. Retained values are historical.",
    unavailable: "Waiting for a committed observation.",
    source_frozen: "The running source has made no progress for more than 500 ms.",
    inhibited: "The controller reports inhibition; attitude is historical.",
    invalid: "The estimator reports invalid attitude.",
    ended: "Source ended. Retained information is historical; motor state is not inferred.",
    paused: "Source paused. The last observation is historical.",
    uninitialized: "Estimator not initialized.",
    initializing: "Estimator initializing.",
    stale: "Accepted attitude is too old in the source clock.",
    awaiting_progress: "Waiting for the source clock to advance in this stream.",
    clock_unavailable: "Host delay cannot yet be bounded. No live attitude is asserted.",
    transport_delayed: "The host delay exceeds the 100 ms display limit.",
    degraded: "Gyro-only attitude. Reference recovery is not inferred.",
    valid: "Fresh production estimator observation.",
};

const pilot = new Pilot();

function paint() {
    set("protocol-version", "v" + version);
    set("protocol-motion", version === 1
        ? "STEP counts are not measured rotation · No position or heading estimate in v1"
        : "STEP counts are not measured rotation · Conditional position and relative heading, not absolute measurements");
    const view = receiver.view(performance.now());
    const f = view.frame, a = f?.attitude;
    set("link", view.connected ? "Connected" : "Disconnected");
    tone("link", view.connected ? "good" : "muted");
    set("status", view.status.toUpperCase().replaceAll("_", " "));
    tone("status", view.status === "valid" ? "good" : view.status === "degraded" ? "warn"
        : ["inhibited", "invalid", "data_error", "transport_delayed", "transport_stale", "source_frozen", "stale"].includes(view.status) ? "bad" : "muted");
    set("notice", notices[view.status]);
    set("source", text(f?.source_kind));
    set("lifecycle", text(f?.run_state));
    set("sample-age", dt(view.sourceAgeUs));
    set("delay", ms(view.delayMs));
    set("arrival", ms(view.arrivalAgeMs));
    set("progress", ms(view.progressAgeMs));
    tone("delay", view.delayMs !== null && view.delayMs > 100 ? "bad" : "muted");
    set("pose-kind", view.live ? "Live tilt" : a?.sample_time_us != null ? "Historical" : "Unavailable");
    tone("pose-kind", view.live ? "good" : "muted");
    set("pitch", angle(a?.pitch_mdeg));
    set("rate", angle(a?.pitch_rate_mdeg_s));
    set("estimator", text(a?.state));
    set("fault", text(a?.fault));
    set("reference", yesNo(a?.reference_ready));
    set("budget", yesNo(a?.gyro_only_budget_available));
    set("sample-time", dt(a?.sample_time_us));
    set("operation", text(f?.operation.state));
    set("operation-provenance", !f ? "No observation" : view.live ? "Observed software status" : "Last observed software status");
    tone("operation", f?.operation.state === "inhibited" ? "bad" : "muted");
    set("stop", text(f?.operation.stop_reason));
    set("end", text(f?.end_reason));
    set("source-time", dt(f?.time_us));
    set("epoch", f?.stream_id ?? "—");
    set("sequence", f ? String(f.sequence) : "—");
    const observations = describeObservations(view);
    set("raw", observations.raw);
    set("raw-accel", observations.accel);
    set("raw-gyro", observations.gyro);
    set("raw-time", observations.rawTime);
    set("raw-accel-values", observations.accelValues);
    set("raw-gyro-values", observations.gyroValues);
    set("wheels", observations.wheels);
    set("wheels-time", observations.wheelsTime);
    set("wheel-left", observations.wheelLeft);
    set("wheel-right", observations.wheelRight);
    set("wheel-track", observations.wheelTrack);
    byId("error").hidden = view.error === null;
    set("error", view.error ?? "");
    updateReconnect(view);
    updateAttitude(view);
    updateDashboard(view);
    updateMotion(view);
    pilot.paint(view);
}

function clearReconnect() {
    if (reconnectTimer !== undefined) window.clearTimeout(reconnectTimer);
    reconnectTimer = undefined;
}

function retryNeeded(view: View) {
    const state = socket?.readyState;
    return shouldReconnect(view.status, state === WebSocket.OPEN ? "open"
        : state === WebSocket.CLOSED ? "closed" : "other", document.hidden);
}

function updateReconnect(view: View) {
    if (!retryNeeded(view)) {
        clearReconnect();
    } else if (reconnectTimer === undefined) {
        const id = generation;
        reconnectTimer = window.setTimeout(() => {
            reconnectTimer = undefined;
            if (id === generation && retryNeeded(receiver.view(performance.now()))) connect();
        }, 1500);
    }
}

async function synchronize(id: number) {
    if (synchronizing || socket?.readyState !== WebSocket.OPEN || id !== generation || document.hidden) return;
    synchronizing = true;
    const t0 = performance.now();
    try {
        const response = await fetch("/api/v1/clock", { cache: "no-store", signal: AbortSignal.timeout(800) });
        if (!response.ok) throw Error("clock response");
        const reply = decodeClock(await response.text());
        const t1 = performance.now();
        if (id === generation && socket?.readyState === WebSocket.OPEN && !document.hidden) {
            receiver.clock.observe(reply, t0, t1);
        }
    } catch {
        // The last bracket expires independently; do not make a failed request fresh.
    } finally {
        if (id === generation) synchronizing = false;
        paint();
    }
}

function connect() {
    pilot.cancel();
    generation++;
    const id = generation;
    synchronizing = false;
    clearReconnect();
    receiver.close();
    socket?.close();
    const url = new URL("/api/v"+version+"/state", location.href);
    url.protocol = location.protocol === "https:" ? "wss:" : "ws:";
    const ws = new WebSocket(url, protocol);
    socket = ws;
    ws.addEventListener("open", () => {
        if (id !== generation) return;
        receiver.open(performance.now());
        if (ws.protocol !== protocol) {
            receiver.reject("timed protocol required");
            ws.close();
            return;
        }
        void synchronize(id);
        paint();
    });
    ws.addEventListener("message", event => {
        if (id !== generation) return;
        receiver.receive(event.data, performance.now());
        paint();
    });
    ws.addEventListener("close", () => {
        if (id !== generation) return;
        receiver.close();
        paint();
    });
    ws.addEventListener("error", () => {
        if (id === generation) ws.close();
    });
    paint();
}

byId("reconnect").addEventListener("click", connect);
window.setInterval(() => { void synchronize(generation); }, 1000);
document.addEventListener("visibilitychange", () => {
    receiver.clock.reset();
    // Discard any clock exchange initiated before a browser suspension,
    // by starting a fresh connection (and requiring new source progress).
    if (!document.hidden) connect();
    paint();
});
function render() { paint(); renderAttitude(); requestAnimationFrame(render); }
initDashboard();
void initAttitude();
connect();
requestAnimationFrame(render);
