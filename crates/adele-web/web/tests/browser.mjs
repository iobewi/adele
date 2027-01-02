import { spawn } from "node:child_process";
import { once } from "node:events";
import { createServer } from "node:net";
import { readFile } from "node:fs/promises";
import assert from "node:assert/strict";
import { chromium } from "playwright";

const executable = process.env.ADELE_WEB_BIN ?? "../../../target/debug/adele-web";
const launchOptions = { headless: true, args: ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"] };
if (process.env.CHROMIUM_PATH) launchOptions.executablePath = process.env.CHROMIUM_PATH;
const browser = await chromium.launch(launchOptions);
const example = JSON.parse((await readFile("../../../docs/gui-design.md", "utf8")).split("```json\n")[1].split("```")[0]);
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
const children = [];
const errors = [];

async function server(mode) {
    const reservation = createServer();
    reservation.listen(0, "127.0.0.1");
    await once(reservation, "listening");
    const port = reservation.address().port;
    await new Promise(resolve => reservation.close(resolve));
    const child = spawn(executable, [mode, String(port)], { stdio: ["pipe", "pipe", "inherit"] });
    children.push(child);
    const ready = new Promise((resolve, reject) => {
        child.stdout.once("data", resolve);
        child.once("error", reject);
        child.once("exit", code => reject(Error("host exited: " + code)));
    });
    let timer;
    try {
        await Promise.race([ready, new Promise((_, reject) => { timer = setTimeout(() => reject(Error("host startup")), 5000); })]);
    } finally { clearTimeout(timer); }
    return { child, url: `http://127.0.0.1:${port}/` };
}

async function newPage() {
    const page = await browser.newPage({ viewport: { width: 1200, height: 900 } });
    page.on("pageerror", e => errors.push(String(e)));
    page.on("console", msg => { if (msg.type() === "error") errors.push(msg.text()); });
    return page;
}

async function status(page, expected) {
    await page.waitForFunction(value => document.getElementById("status")?.textContent === value, expected, { timeout: 5000 });
}

try {
    const f6 = await server("f6");
    const page = await newPage();
    await page.goto(new URL("/?protocol=v1", f6.url).href);
    await status(page, "VALID");
    assert.equal(await page.locator("#source").textContent(), "simulated");
    assert.equal(await page.locator("#pose-kind").textContent(), "Live tilt");
    const seq = Number(await page.locator("#sequence").textContent());
    await page.waitForFunction(n => Number(document.getElementById("sequence")?.textContent) > n + 10, seq);
    await page.waitForFunction(() => document.getElementById("plot-state-pitch")?.textContent?.startsWith("Last recorded"));
    await page.waitForFunction(() => document.getElementById("attitude-model-status")?.textContent === "Live tilt", null, { timeout: 15000 });
    await page.locator("#plot-window").selectOption("5");
    await page.locator("#freeze-plots").click();
    assert.equal(await page.locator("#freeze-plots").getAttribute("aria-pressed"), "true");
    const frozenValue = await page.locator("#plot-state-pitch").textContent();
    const before = Number(await page.locator("#sequence").textContent());
    await page.waitForFunction(n => Number(document.getElementById("sequence")?.textContent) > n + 5, before);
    assert.equal(await page.locator("#plot-state-pitch").textContent(), frozenValue);
    await page.locator("#freeze-plots").click();
    assert.equal(await page.locator("#freeze-plots").getAttribute("aria-pressed"), "false");
    assert.equal(await page.locator("#status").textContent(), "VALID");
    if (process.env.ADELE_SCREENSHOT) await page.screenshot({ path: process.env.ADELE_SCREENSHOT, fullPage: true });
    console.log("Browser F6: live production telemetry, source progress and same-origin assets");
    await page.close();

    // Delay application delivery while preserving the original host stamp, so
    // valid envelopes and advancing source do not conceal a backlog.
    const delayed = await newPage();
    const timers = new Set();
    await delayed.routeWebSocket("**/api/v1/state", ws => {
        const upstream = ws.connectToServer();
        upstream.onMessage(message => {
            const timer = setTimeout(() => { timers.delete(timer); ws.send(message); }, 300);
            timers.add(timer);
        });
    });
    await delayed.goto(new URL("/?protocol=v1", f6.url).href);
    await status(delayed, "TRANSPORT DELAYED");
    assert.equal(await delayed.locator("#pose-kind").textContent(), "Historical");
    console.log("Browser delayed frames: 300 ms application backlog is not live");
    for (const timer of timers) clearTimeout(timer);
    await delayed.close();

    const real = await server("stdin");
    const input = structuredClone(example);
    input.source_kind = "real";
    input.acquisition = { sample_time_us: input.time_us,
        specific_force_ug: { status: "saturated", value: null },
        angular_velocity_mdeg_s: { status: "missing", value: null } };
    input.wheels = { sample_time_us: input.time_us, track_width_um: 100000,
        left: { emitted_steps: 0, radius_um: 50000, steps_per_revolution: 200 },
        right: { emitted_steps: 0, radius_um: 50000, steps_per_revolution: 200 } };
    const emit = () => real.child.stdin.write(JSON.stringify(input) + "\n");
    emit();
    await sleep(100);
    const reopened = await newPage();
    await reopened.goto(new URL("/?protocol=v1", real.url).href);
    await status(reopened, "AWAITING PROGRESS");
    const initialEpoch = await reopened.locator("#epoch").textContent();
    await status(reopened, "TRANSPORT STALE");
    assert.match(await reopened.locator("#raw").textContent(), /^Historical/);
    assert.equal(await reopened.locator("#wheels").textContent(), "Historical");
    input.sequence++; input.time_us += 100; emit();
    // Require actual source progress after the cached epoch state.
    await status(reopened, "VALID");
    assert.equal(await reopened.locator("#source").textContent(), "real");
    assert.equal(await reopened.locator("#raw").textContent(), "Current · 0/2 measurements reported available");
    assert.equal(await reopened.locator("#raw-accel").textContent(), "Current · saturated");
    assert.equal(await reopened.locator("#raw-gyro").textContent(), "Current · missing");
    assert.equal(await reopened.locator("#wheels").textContent(), "Current");
    assert.match(await reopened.locator("#raw-time").textContent(), /age at capture 0.100 ms/);
    // Recovery cancels a pending retry. Keep producing across its deadline.
    for (let n = 0; n < 40; n++) {
        await sleep(50);
        input.sequence++; input.time_us += 100; emit();
    }
    assert.equal(await reopened.locator("#epoch").textContent(), initialEpoch);
    // A lateral or inverted real-source attitude is drawable, not hidden
    // by the old planar schematic restriction.
    const Q = 2 ** 30;
    for (const [up, upright] of [[[0, Q, 0], true], [[0, 0, -Q], false]]) {
        input.sequence++; input.time_us += 100;
        Object.assign(input.attitude, { sample_time_us: input.time_us,
            up_q30: up, upright_hemisphere: upright, pitch_mdeg: 0, pitch_rate_mdeg_s: 0 });
        emit();
        await reopened.waitForFunction(t => document.getElementById("attitude-model-time")?.textContent ===
            "Source sample: " + (t / 1e6).toFixed(6) + " s", input.time_us);
        assert.equal(await reopened.locator("#attitude-model-status").textContent(), "Live tilt");
    }
    // Silence genuinely lasting beyond the retry interval creates a new
    // stream, and the cached running observation cannot become live.
    await status(reopened, "TRANSPORT STALE");
    await reopened.waitForFunction(epoch => {
        const current = document.getElementById("epoch")?.textContent;
        return current && current !== "—" && current !== epoch;
    }, initialEpoch, { timeout: 5000 });
    assert.equal(await reopened.locator("#pose-kind").textContent(), "Historical");
    assert.match(await reopened.locator("#raw").textContent(), /^Historical/);
    input.sequence++; input.time_us += 100; emit();
    await status(reopened, "VALID");
    input.sequence++; input.time_us += 100;
    input.run_state = "ended"; input.end_reason = "protection";
    input.operation = { state: "inhibited", stop_reason: "watchdog" };
    emit();
    await status(reopened, "INHIBITED");
    assert.equal(await reopened.locator("#attitude-model-status").textContent(), "Historical tilt");
    await sleep(700);
    assert.equal(await reopened.locator("#status").textContent(), "INHIBITED");
    assert.equal(await reopened.locator("#stop").textContent(), "watchdog");
    assert.equal(await reopened.locator("#end").textContent(), "protection");
    await reopened.locator("#reconnect").click();
    await status(reopened, "INHIBITED");
    assert.equal(await reopened.locator("#stop").textContent(), "watchdog");
    console.log("Browser synthetic real ingress: cached frame gated, recovery, terminal heartbeat and reconnect");
    await reopened.close();
    assert.deepEqual(errors, []);
} finally {
    await browser.close();
    for (const child of children) {
        if (child.exitCode === null) {
            const done = once(child, "exit");
            child.kill();
            await done;
        }
    }
}
