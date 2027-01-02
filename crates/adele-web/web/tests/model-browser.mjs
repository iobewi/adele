import { spawn } from "node:child_process";
import { once } from "node:events";
import { createServer } from "node:net";
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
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
    // Genuine GPU context loss. Retain the selected camera and hidden part.
    // The restored canvas must contain the same rendered pixels without
    // clicking, resizing or otherwise stimulating a new render.
    await page.locator("#view-right").click();
    await page.locator("#left-visible").uncheck();
    const before = await page.locator("#model-canvas").screenshot();
    await page.evaluate(() => {
        const gl = document.getElementById("model-canvas").getContext("webgl2");
        window.testLoseContext = gl.getExtension("WEBGL_lose_context");
        if (!window.testLoseContext) throw Error("missing WEBGL_lose_context");
        window.testLoseContext.loseContext();
    });
    await page.waitForFunction(() => document.getElementById("model-status")?.dataset.state === "lost");
    assert.equal(await page.locator("#model-canvas").isHidden(), true);
    for (const id of ["view-front","view-right","view-top","view-iso","body-visible","left-visible","right-visible"])
        assert.equal(await page.locator("#" + id).isDisabled(), true);
    await page.evaluate(() => window.testLoseContext.restoreContext());
    await page.waitForFunction(() => document.getElementById("model-status")?.dataset.state === "ready", null, {timeout: 15000});
    assert.equal(await page.locator("#left-visible").isChecked(), false);
    assert.equal(await page.locator("#left-visible").isEnabled(), true);
    const after = await page.locator("#model-canvas").screenshot();
    assert.deepEqual(after, before, "restored static frame must preserve camera and visibility without interaction");
    await page.locator("#left-visible").check();
    await page.locator("#view-iso").click();
    if (process.env.ADELE_SCREENSHOT) await page.screenshot({path: process.env.ADELE_SCREENSHOT});
    await page.setViewportSize({width: 350,height: 800});
    await page.waitForTimeout(100);
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    assert.deepEqual(errors, []);

    // A valid alternate GLB with one primitive removed must report the
    // changed count: the browser must not read the original manifest/count.
    const source = await readFile(new URL("../public/models/adele.glb", import.meta.url));
    const jsonLength = source.readUInt32LE(12);
    const document = JSON.parse(source.subarray(20, 20 + jsonLength).toString());
    const primitives = document.meshes[0].primitives;
    assert(primitives.length > 1);
    const removed = primitives.pop();
    const expected = document.meshes.reduce((sum, mesh) => sum + mesh.primitives.reduce(
        (n, p) => n + document.accessors[p.indices ?? p.attributes.POSITION].count / 3, 0), 0);
    assert(expected < 134244 && document.accessors[removed.indices].count > 0);
    const json = Buffer.from(JSON.stringify(document));
    const padded = Buffer.concat([json, Buffer.alloc((4-json.length%4)%4, 32)]);
    const bin = source.subarray(20 + jsonLength);
    const header = Buffer.alloc(20);
    header.write("glTF"); header.writeUInt32LE(2, 4);
    header.writeUInt32LE(header.length + padded.length + bin.length, 8);
    header.writeUInt32LE(padded.length, 12); header.write("JSON", 16);
    const alternate = Buffer.concat([header, padded, bin]);
    const alternatePage = await browser.newPage();
    await alternatePage.route("**/assets/adele.glb", route => route.fulfill({
        status: 200, contentType: "model/gltf-binary", body: alternate
    }));
    await alternatePage.goto(url + "/model");
    await alternatePage.waitForFunction(() => globalThis.document.getElementById("model-status")?.dataset.state === "ready", null, {timeout: 15000});
    assert.match(await alternatePage.locator("#model-status").textContent(), new RegExp(expected.toLocaleString("en-US") + " triangles"));
    await alternatePage.close();
    await page.locator('a[href="/"]').click();
    await page.waitForFunction(() => document.getElementById("status")?.textContent === "VALID");
    console.log("CAD static page: GLB loaded, camera modes, part isolation, live triangle count, WebGL recovery, mobile layout and telemetry navigation passed");
} finally {
    if (browser) await browser.close();
    if (child.exitCode === null) { child.kill(); await once(child, "exit"); }
}
