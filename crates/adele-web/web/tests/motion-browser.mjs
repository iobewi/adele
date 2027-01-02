import { chromium } from "playwright";
import { spawn } from "node:child_process";
import assert from "node:assert/strict";
const executable = process.env.ADELE_HOST ?? "../../../target/release/adele-web";
const browser = await chromium.launch({executablePath:process.env.CHROMIUM_PATH || undefined,
    args:["--no-sandbox","--use-gl=angle","--use-angle=swiftshader","--enable-unsafe-swiftshader"]});
for (const [mode,port] of [["f6",18881],["f1",18882]]) {
    const child=spawn(executable,[mode,String(port)],{stdio:["ignore","pipe","inherit"]});
    try {
        await new Promise((resolve,reject)=>{
            const timeout=setTimeout(()=>reject(Error("host startup")),10000);
            child.once("error",reject);
            child.stdout.once("data",()=>{clearTimeout(timeout);resolve();});
        });
        const page=await browser.newPage({viewport:{width:1200,height:900}});
        const errors=[];
        page.on("pageerror",error=>errors.push(String(error)));
        await page.goto("http://127.0.0.1:"+port+"/");
        assert.equal(await page.locator("#protocol-version").textContent(),"v2");
        assert.match(await page.locator("#protocol-motion").textContent(),/Conditional position and relative heading/);
        if(mode==="f6"){
            await page.waitForFunction(()=>document.getElementById("motion-status")?.textContent==="Conditional · current",null,{timeout:30000});
            assert.match(await page.locator("#motion-x").textContent(),/^-?\d+\.\d+ m$/);
            assert.equal(await page.locator("#motion-path-state").textContent(),"Conditional trajectory");
            assert.match(await page.locator("#motion-window").textContent(),/^\d+\.\d+ ms$/);
        }else{
            await page.waitForFunction(()=>document.getElementById("motion-status")?.textContent==="Unavailable · wheels unavailable",null,{timeout:30000});
            assert.equal(await page.locator("#motion-x").textContent(),"—");
        }
        assert.deepEqual(errors,[]);
        await page.close();
        console.log(mode+" v2 motion display PASS");
    }finally{child.kill();}
}
await browser.close();
