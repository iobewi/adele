// Local interactive test against an actual bench host, not a CI qualification.
import assert from "node:assert/strict";
import { chromium } from "playwright";
const base = process.env.ADELE_BENCH_URL ?? "http://127.0.0.1:8080";
const browser = await chromium.launch({executablePath:process.env.CHROMIUM_PATH,
    headless:true,args:process.env.ADELE_PILOT_ONLY==="1" ? ["--disable-gpu","--disable-software-rasterizer"] : ["--use-gl=angle","--use-angle=swiftshader","--enable-unsafe-swiftshader"]});
try {
    const errors=[];
    const mobileOnly=process.env.ADELE_PILOT_MOBILE_ONLY==="1";
    const readyInput = p => p.waitForFunction(()=>document.querySelector("#pilot-stick")?.getAttribute("aria-disabled")==="false",null,{timeout:20000});
    const ready=async p=>{
        await p.goto(base);
        // Optional isolated input test on machines without hardware WebGL.
        // Never use this mode as evidence of full dashboard performance.
        if (process.env.ADELE_PILOT_ONLY === "1")
            await p.evaluate(()=>document.querySelector(".dashboard").style.display="none");
        await readyInput(p);
    };
    const accepted=async (p,speed)=>{
        await p.waitForFunction(s=>document.querySelector("#pilot-result")?.textContent?.includes("Accepted speed request: "+s+" m/s"),speed,{timeout:4000});
    };
    let x0=null,x1=null;
    if (!mobileOnly) {
        const page = await browser.newPage({viewport:{width:1280,height:900}});
        page.on("pageerror",e=>errors.push(String(e)));
        await ready(page);
        // STOP must work before the first steering gesture, after an idle push.
        await page.locator("#pilot-force").selectOption("2000");
        await readyInput(page);
        await page.locator("#pilot-push-forward").click();
        await page.waitForFunction(()=>document.querySelector("#pilot-result")?.textContent?.includes("Physical force started"));
        await page.locator("#pilot-stop").click();
        await accepted(page,"0.000");
        // Focus is still on STOP; directional keys must nevertheless work.
        x0=Number.parseFloat(await page.locator("#motion-x").textContent());
        await readyInput(page);
        await page.keyboard.down("ArrowUp");
        await accepted(page,"0.150");
        await page.waitForTimeout(1400);
        x1=Number.parseFloat(await page.locator("#motion-x").textContent());
        assert.ok(x1>x0+0.01,`expected real forward movement: ${x0} -> ${x1}`);
        await page.keyboard.up("ArrowUp");
        await accepted(page,"0.000");
        await readyInput(page);
        await page.keyboard.down("ArrowDown");
        await accepted(page,"-0.150");
        await page.keyboard.up("ArrowDown");
        await accepted(page,"0.000");
        await readyInput(page);
        await page.locator("#pilot-push-forward").click();
        await page.waitForFunction(()=>document.querySelector("#pilot-result")?.textContent?.includes("Physical force started"));
        await page.locator("#pilot-speed").focus();
        await readyInput(page);
        await page.keyboard.down("ArrowUp");
        await accepted(page,"0.150");
        await page.keyboard.up("ArrowUp");
        await accepted(page,"0.000");
        await page.close();
    }

    const context=await browser.newContext({viewport:{width:390,height:844},isMobile:true,hasTouch:true,deviceScaleFactor:1});
    const mobile=await context.newPage();
    mobile.on("pageerror",e=>errors.push(String(e)));
    await ready(mobile);
    const stick=mobile.locator("#pilot-stick");
    await stick.scrollIntoViewIfNeeded();
    const box=await stick.boundingBox();
    assert.ok(box);
    const cdp=await context.newCDPSession(mobile);
    const touch={x:box.x+box.width/2,y:box.y+box.height*.10};
    for (let i=0;i<16;i++) {
        await readyInput(mobile);
        await cdp.send("Input.dispatchTouchEvent",{type:"touchStart",touchPoints:[touch]});
        await accepted(mobile,"0.150");
        await cdp.send("Input.dispatchTouchEvent",{type:"touchEnd",touchPoints:[]});
        await accepted(mobile,"0.000");
    }
    assert.ok(await mobile.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
    assert.deepEqual(errors,[]);
    console.log("16 touch gestures and releases passed.",{desktop:!mobileOnly,x0,x1,pilotOnly:process.env.ADELE_PILOT_ONLY==="1"});
} finally { await browser.close(); }
