// Local, functional browser test with synthetic state v1. The real-host
// regression remains tests/browser.mjs; no qualification job is added.
import assert from "node:assert/strict";
import { createServer } from "node:http";
import { once } from "node:events";
import { readFile } from "node:fs/promises";
import { chromium } from "playwright";

const example = JSON.parse((await readFile("../../../docs/gui-design.md", "utf8")).split("```json\n")[1].split("```")[0]);
const stamp = () => Math.round(performance.now() * 1000);
const assets = new Map([
    ["/", ["public/index.html", "text/html"]], ["/assets/app.js", ["public/app.js", "text/javascript"]],
    ["/assets/style.css", ["public/style.css", "text/css"]], ["/assets/adele.glb", ["public/models/adele.glb", "model/gltf-binary"]],
]);
const server = createServer(async (req, res) => {
    const path = new URL(req.url, "http://127.0.0.1").pathname;
    if (path === "/api/v1/clock") {
        res.writeHead(200, { "Content-Type": "application/json" });
        res.end(JSON.stringify({ clock_id: "test", host_time_us: stamp() }));
    } else if (assets.has(path)) {
        const [file, type] = assets.get(path);
        res.writeHead(200, { "Content-Type": type }); res.end(await readFile(file));
    } else { res.writeHead(404); res.end(); }
});
server.listen(0, "127.0.0.1");
await once(server, "listening");
let browser, timer;
try {
    browser = await chromium.launch({ executablePath: process.env.CHROMIUM_PATH, headless: process.env.ADELE_HEADFUL !== "1",
        args: process.env.ADELE_GPU === "1" ? [] : ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"] });
    const page = await browser.newPage({ viewport: { width: 1920, height: 1080 } });
    const errors = [];
    page.on("pageerror", e => errors.push(String(e)));
    let frame = structuredClone(example), pitch = 0, roll = 0, running = true, motion = false;
    const Q = 2 ** 30;
    await page.routeWebSocket("**/api/v1/state", ws => {
        timer = setInterval(() => {
            if (running) {
                if (motion) {
                    const t = frame.time_us / 1e6;
                    pitch = 4 * Math.sin(t * 3);
                    roll = 2 * Math.cos(t * 2);
                }
                frame.time_us += 16667;
                frame.attitude.sample_time_us = frame.time_us;
                const p = pitch * Math.PI/180, r = roll * Math.PI/180;
                frame.attitude.up_q30 = [-Math.sin(p), Math.cos(p)*Math.sin(r), Math.cos(p)*Math.cos(r)].map(v => Math.round(v*Q));
                frame.attitude.upright_hemisphere = frame.attitude.up_q30[2] >= 0;
                frame.attitude.pitch_mdeg = Math.round(Math.atan2(-frame.attitude.up_q30[0], Math.hypot(...frame.attitude.up_q30.slice(1))) * 180/Math.PI*1000);
            }
            ws.send(JSON.stringify({ transport_version: 1, clock_id:"test", published_us: stamp(), state: frame }));
            frame.sequence++;
        }, 1000/60);
    });
    const wait = (text) => page.waitForFunction(t => document.getElementById("attitude-model-status")?.textContent === t, text, {timeout: 15000});
    await page.goto("http://127.0.0.1:" + server.address().port + "/?protocol=v1");
    await wait("Live tilt");
    const canvas = page.locator("#attitude-canvas");
    if (process.env.ADELE_PERF_SECONDS) {
        motion = true;
        await page.locator("#plot-window").selectOption("60");
        await page.evaluate(() => window.scrollTo(0, 0));
        const result = await page.evaluate(seconds => new Promise(resolve => {
            const times = [];
            let live = 0, start, previous;
            function tick(now) {
                start ??= now;
                if (previous !== undefined) times.push(now - previous);
                previous = now;
                if (document.getElementById("attitude-model-status").textContent === "Live tilt") live++;
                if (now - start < seconds * 1000) requestAnimationFrame(tick);
                else {
                    const duration = now - start;
                    times.sort((a,b) => a-b);
                    const percentile = p => times[Math.ceil(p * times.length)-1];
                    resolve({ durationMs: duration, meanFps: times.length * 1000 / duration,
                        p50Ms: percentile(.5), p95Ms: percentile(.95), p99Ms: percentile(.99),
                        liveFraction: live / (times.length+1), viewport: [innerWidth, innerHeight],
                        browser: navigator.userAgent });
                }
            }
            requestAnimationFrame(tick);
        }), Number(process.env.ADELE_PERF_SECONDS));
        console.log("Exploratory synthetic render measurement:", JSON.stringify(result));
        motion = false; pitch = 0; roll = 0;
        await page.waitForTimeout(300);
    }
    const upright = await canvas.screenshot();
    pitch = 30; roll = 20;
    await page.waitForTimeout(300);
    await wait("Live tilt");
    const tilted = await canvas.screenshot();
    if (process.env.ADELE_SCREENSHOT) await page.screenshot({path: process.env.ADELE_SCREENSHOT});
    assert.notDeepEqual(tilted, upright, "combined tilt changes rendered model");
    pitch = 0; roll = 180;
    await page.waitForTimeout(300);
    await wait("Live tilt");
    assert.notDeepEqual(await canvas.screenshot(), tilted, "inverted model remains rendered");
    // Hide the rate chart without hiding the 3D view. Its readout must
    // continue to follow source provenance even when its canvas is culled.
    await page.locator("#chart-rate").evaluate(node => { node.style.display = "none"; });
    await page.waitForFunction(() => document.getElementById("plot-state-rate")?.textContent?.includes("Current at capture"));
    running = false;
    await wait("Historical tilt");
    await page.waitForFunction(() => document.getElementById("plot-state-rate")?.textContent?.includes("Historical"));
    await page.locator("#chart-rate").evaluate(node => { node.style.display = ""; });
    assert.equal(await canvas.getAttribute("class"), "historical");
    const sample = await page.locator("#attitude-model-time").textContent();
    await page.waitForTimeout(150);
    assert.equal(await page.locator("#attitude-model-time").textContent(), sample);
    frame = structuredClone(example); frame.stream_id = "next"; frame.source_kind = "real";
    frame.run_state = "ended"; frame.end_reason = "completed";
    // A new epoch without a live pose must clear the old pose.
    await wait("Unavailable");
    assert.equal(await page.locator("#attitude-model-time").textContent(), "No drawable sample");
    assert.deepEqual(errors, []);
    console.log("Tilt browser: live combined/inverted attitude, historical pose and offscreen plot label, epoch reset");
} finally {
    clearInterval(timer);
    await browser?.close();
    await new Promise(resolve => server.close(resolve));
}
