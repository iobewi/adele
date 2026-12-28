import { spawn } from "node:child_process";
import { once } from "node:events";
import { createServer } from "node:net";
import assert from "node:assert/strict";
import { chromium } from "playwright";

const reservation = createServer();
reservation.listen(0, "127.0.0.1");
await once(reservation, "listening");
const port = reservation.address().port;
await new Promise(resolve => reservation.close(resolve));
const child = spawn(process.env.ADELE_WEB_BIN ?? "../../../target/debug/adele-web",
    ["f6", String(port)], { stdio: ["ignore", "pipe", "inherit"] });
let browser;
try {
    await Promise.race([once(child.stdout, "data"), once(child, "exit").then(() => { throw Error("host exited"); })]);
    browser = await chromium.launch({ headless: true, executablePath: process.env.CHROMIUM_PATH,
        args: ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"] });
    const page = await browser.newPage({ viewport: { width: 1200, height: 900 } });
    const errors = [], sockets = [];
    page.on("pageerror", e => errors.push(String(e)));
    page.on("console", msg => { if (msg.type() === "error") errors.push(msg.text()); });
    page.on("websocket", ws => sockets.push(ws.url()));
    const url = "http://127.0.0.1:" + port;
    await page.goto(url + "/model");
    await page.waitForFunction(() => document.getElementById("model-status")?.dataset.state === "ready", null, { timeout: 15000 });
    assert.match(await page.locator("#model-status").textContent(), /134,244 triangles/);
    assert.deepEqual(sockets, []); // static inspection is not a telemetry consumer
    for (const id of ["view-front","view-right","view-top","view-iso"]) {
        await page.locator("#" + id).click();
    }
    for (const id of ["body-visible","left-visible","right-visible"]) {
        await page.locator("#" + id).uncheck();
        await page.locator("#" + id).check();
    }
    if (process.env.ADELE_SCREENSHOT) await page.screenshot({path: process.env.ADELE_SCREENSHOT});
    await page.setViewportSize({width: 350,height: 800});
    await page.waitForTimeout(100);
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    assert.deepEqual(errors, []);
    await page.locator('a[href="/"]').click();
    await page.waitForFunction(() => document.getElementById("status")?.textContent === "VALID");
    console.log("CAD static page: GLB loaded, camera modes, part isolation, mobile layout and telemetry navigation passed");
} finally {
    if (browser) await browser.close();
    if (child.exitCode === null) { child.kill(); await once(child, "exit"); }
}
