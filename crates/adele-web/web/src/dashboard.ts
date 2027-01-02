import { PlotHistory, plotNames, type PlotName, type PlotPoint } from "./history";
import type { View } from "./receiver";
import { currentObservationContext } from "./observations";

const colors = ["#62d7b4", "#79abf9", "#f0bf75"];
const titles: Record<PlotName, { labels: string[]; unit: string; minSpan: number; bounds?: [number, number]; guide?: number }> = {
    pitch: { labels: ["Pitch"], unit: "°", minSpan: 2 },
    rate: { labels: ["Pitch rate"], unit: "°/s", minSpan: 4 },
    accel: { labels: ["X", "Y", "Z"], unit: "g", minSpan: 1 },
    gyro: { labels: ["X", "Y", "Z"], unit: "°/s", minSpan: 4 },
    wheelRate: { labels: ["Left", "Right"], unit: "step/s", minSpan: 10 },
    wheelAngle: { labels: ["Left", "Right"], unit: "rad", minSpan: 0.1 },
    score: { labels: ["Raw", "Effective"], unit: "%", minSpan: 100, bounds: [0, 100] },
    delay: { labels: ["Upper bound"], unit: "ms", minSpan: 100, guide: 100 },
};
const el = (id: string) => document.getElementById(id)!;
const canvases = Object.fromEntries(plotNames.map(n => [n, el("chart-" + n) as HTMLCanvasElement])) as Record<PlotName, HTMLCanvasElement>;
type Snapshot = { now: number; series: Record<PlotName, PlotPoint[]> };
const history = new PlotHistory();
let frozen: Snapshot | null = null;
let windowSeconds = 10;
let lastDraw = -Infinity;
let lastView: View | null = null;
let chartFramePending = false;
const visibleCharts = new Set<PlotName>(plotNames);

function draw(name: PlotName, points: PlotPoint[], now: number) {
    const canvas = canvases[name], rect = canvas.getBoundingClientRect();
    if (rect.width < 1 || rect.height < 1) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = rect.width, h = rect.height;
    const pw = Math.round(w * dpr), ph = Math.round(h * dpr);
    if (canvas.width !== pw || canvas.height !== ph) { canvas.width = pw; canvas.height = ph; }
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    const spec = titles[name], start = now - windowSeconds * 1e6;
    // Avoid allocating filtered point/value arrays on each chart refresh.
    let first = 0;
    while (first < points.length && points[first].time < start) first++;
    let lastIndex = first;
    let low = 0, high = spec.guide ?? 0, hasValues = false;
    while (lastIndex < points.length && points[lastIndex].time <= now) {
        for (const v of points[lastIndex++].values) {
            if (v !== null && Number.isFinite(v)) {
                low = Math.min(low, v); high = Math.max(high, v); hasValues = true;
            }
        }
    }
    if (spec.bounds) [low, high] = spec.bounds;
    else {
        const pad = Math.max((high - low) * 0.1, (spec.minSpan - (high - low)) / 2, 0.000001);
        low -= pad; high += pad;
    }
    const left = 55, right = Math.max(left + 1, w - 12), top = 12, bottom = h - 25;
    const px = (t: number) => left + (t - start) / (windowSeconds * 1e6) * (right - left);
    const py = (v: number) => bottom - (v - low) / (high - low) * (bottom - top);
    ctx.font = "11px system-ui"; ctx.lineWidth = 1; ctx.fillStyle = "#97a9bb";
    ctx.textAlign = "right";
    for (let i = 0; i <= 4; i++) {
        const value = low + (high - low) * i / 4, y = py(value);
        ctx.strokeStyle = "#2b3a49"; ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(right, y); ctx.stroke();
        ctx.fillText(Number(value.toPrecision(3)).toString(), left - 6, y + 3);
    }
    ctx.textAlign = "center";
    for (let i = 0; i <= 4; i++) {
        const x = left + (right-left)*i/4;
        ctx.strokeStyle = "#253443"; ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke();
        ctx.fillText(i === 4 ? "0 s" : "-" + Number((windowSeconds * (4-i)/4).toFixed(2)) + " s", x, h-7);
    }
    if (spec.guide !== undefined) {
        ctx.strokeStyle = "#b36b62"; ctx.setLineDash([4,4]); ctx.beginPath();
        ctx.moveTo(left, py(spec.guide)); ctx.lineTo(right, py(spec.guide)); ctx.stroke(); ctx.setLineDash([]);
    }
    ctx.save(); ctx.beginPath(); ctx.rect(left, top, right-left, bottom-top); ctx.clip();
    for (let j = 0; j < spec.labels.length; j++) {
        ctx.strokeStyle = colors[j]; ctx.fillStyle = colors[j]; ctx.lineWidth = 1.5;
        let pen = false;
        ctx.beginPath();
        for (let i = first; i < lastIndex; i++) {
            const p = points[i];
            const v = p.values[j];
            if (p.gap || v === null || !Number.isFinite(v)) pen = false;
            if (v === null || !Number.isFinite(v)) continue;
            const x = px(p.time), y = py(v);
            if (!pen) { ctx.moveTo(x, y); ctx.lineTo(x+0.6,y); pen = true; }
            else ctx.lineTo(x,y);
        }
        ctx.stroke();
    }
    ctx.restore();
    if (!hasValues) {
        ctx.fillStyle = "#9cabb8"; ctx.textAlign = "center";
        ctx.fillText("No usable samples in this window", (left+right)/2, (top+bottom)/2);
    }
}

function updateLabel(name: PlotName, points: PlotPoint[], now: number) {
    const status = el("plot-state-" + name);
    const spec = titles[name], start = now - windowSeconds * 1e6;
    // The series is chronological. Determine readout provenance even
    // when the canvas is offscreen, without scanning the whole window.
    let i = points.length - 1;
    while (i >= 0 && points[i].time > now) i--;
    const last = i >= 0 && points[i].time >= start ? points[i] : undefined;
    let hasValues = false;
    for (; i >= 0 && points[i].time >= start; i--) {
        if (points[i].values.some(v => v !== null && Number.isFinite(v))) {
            hasValues = true;
            break;
        }
    }
    const v = lastView, f = v?.frame;
    const context = v !== null && currentObservationContext(v);
    const raw = f?.acquisition;
    let current = false;
    if (v && f && last && !frozen) {
        if (name === "pitch" || name === "rate" || name === "score")
            current = v.live && last.time === f.attitude.sample_time_us;
        else if (name === "accel" || name === "gyro")
            current = context && v.acquisition === "available" && last.time === raw?.sample_time_us
                && (name === "accel" ? raw?.specific_force_ug : raw?.angular_velocity_mdeg_s)?.status === "available";
        else if (name === "wheelRate" || name === "wheelAngle")
            current = context && v.wheels === "available" && last.time === f.wheels?.sample_time_us;
        else current = context && last.time === f.time_us;
    }
    const label = frozen ? "Frozen" : current ? "Current at capture" : "Historical";
    const text = last && hasValues
        ? "Last recorded · " + label + " · " + last.values.map((v,i) => spec.labels[i] + " " + (v === null ? "—" : Number(v.toPrecision(4)) + " " + spec.unit)).join("  ·  ")
        : "No samples";
    if (status.textContent !== text) status.textContent = text;
}

function updateLabels() {
    const now = frozen?.now ?? history.now;
    for (const name of plotNames)
        updateLabel(name, frozen?.series[name] ?? history.series[name].points, now);
}

function render() {
    const now = frozen?.now ?? history.now;
    for (const name of visibleCharts)
        draw(name, frozen?.series[name] ?? history.series[name].points, now);
    updateLabels();
}

function setFreeze(value: boolean) {
    frozen = value ? { now: history.now, series: Object.fromEntries(plotNames.map(n => [n, history.series[n].points.slice()])) as Snapshot["series"] } : null;
    el("freeze-plots").textContent = frozen ? "Resume plots" : "Freeze plots";
    el("freeze-plots").setAttribute("aria-pressed", String(frozen !== null));
    render();
}

export function updateDashboard(view: View) {
    const previousEpoch = history.epoch;
    const previous = lastView;
    history.record(view);
    lastView = view;
    if (frozen && history.epoch !== previousEpoch) setFreeze(false);
    const context = currentObservationContext(view);
    // Refresh on validity transitions immediately. Ordinary numeric
    // readouts follow the 10 Hz refresh, even if no canvas is visible.
    if (!previous || previousEpoch !== history.epoch
        || previous.status !== view.status || previous.live !== view.live
        || previous.acquisition !== view.acquisition || previous.wheels !== view.wheels
        || currentObservationContext(previous) !== context)
        updateLabels();
    el("plot-provenance").textContent = frozen ? "Frozen chart snapshot · historical data"
        : context ? "Source time · recorded observations (gaps are not interpolated)"
            : "Historical chart data · waiting for usable telemetry";
    const now = performance.now();
    if (!frozen && !chartFramePending && now - lastDraw >= 100) {
        chartFramePending = true;
        requestAnimationFrame(() => {
            chartFramePending = false;
            lastDraw = performance.now();
            if (!frozen) render();
        });
    }
}

export function initDashboard() {
    const observer = new IntersectionObserver(entries => {
        for (const entry of entries) {
            const name = entry.target.id.slice("chart-".length) as PlotName;
            if (entry.isIntersecting) visibleCharts.add(name); else visibleCharts.delete(name);
        }
        render(); // refresh newly visible charts, including frozen ones
    });
    for (const name of plotNames) observer.observe(canvases[name]);
    const select = el("plot-window") as HTMLSelectElement;
    select.addEventListener("change", () => { windowSeconds = Number(select.value); render(); });
    el("freeze-plots").addEventListener("click", () => { setFreeze(!frozen); if (lastView) updateDashboard(lastView); });
    window.addEventListener("resize", render);
}
