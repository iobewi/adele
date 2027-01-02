import { mkdir, readFile, writeFile } from "node:fs/promises";
import { execFileSync } from "node:child_process";
import { build } from "esbuild";
import Ajv2020 from "ajv/dist/2020.js";
import standalone from "ajv/dist/standalone/index.js";

const args = new Set(process.argv.slice(2));
await mkdir(".build", { recursive: true });
const schema = JSON.parse(await readFile("../../../docs/gui-state-v1.schema.json", "utf8"));
const ajv = new Ajv2020({ strict: true, strictTypes: false, code: { source: true } });
await writeFile(".build/state-validator.cjs", standalone(ajv, ajv.compile(schema)));
const schemaV2 = JSON.parse(await readFile("../../../docs/gui-state-v2.schema.json", "utf8"));
await writeFile(".build/state-v2-validator.cjs", standalone(ajv, ajv.compile(schemaV2)));
await writeFile(".build/state-v2-validator.d.cts", "declare function validate(value: unknown): boolean; export = validate;\n");
await writeFile(".build/state-validator.d.cts", "declare function validate(value: unknown): boolean; export = validate;\n");
execFileSync(process.execPath, ["node_modules/typescript/bin/tsc", "--noEmit"], { stdio: "inherit" });
const ajvLicense = await readFile("node_modules/ajv/LICENSE", "utf8");
const browser = await build({
    entryPoints: ["src/app.ts"], bundle: true, minify: true,
    supported: { "template-literal": false },
    platform: "browser", target: "es2022", legalComments: "inline", write: false,
    banner: { js: "/* Ajv bundled runtime license:\n" + ajvLicense + "*/\n/* Three.js bundled runtime license:\n" + await readFile("node_modules/three/LICENSE", "utf8") + "*/" },
});
const output = browser.outputFiles[0].contents;
if (args.has("--check")) {
    if (!Buffer.from(output).equals(await readFile("public/app.js"))) {
        throw new Error("Committed browser bundle differs; run npm run build");
    }
} else if (!args.has("--test")) {
    await writeFile("public/app.js", output);
}
const threeLicense = await readFile("node_modules/three/LICENSE", "utf8");
const cad = await build({
    entryPoints: ["src/model.ts"], bundle: true, minify: true,
    platform: "browser", target: "es2022", legalComments: "inline", write: false,
    banner: { js: "/* Three.js bundled runtime license:\n" + threeLicense + "*/" },
});
const modelOutput = cad.outputFiles[0].contents;
if (args.has("--check")) {
    if (!Buffer.from(modelOutput).equals(await readFile("public/model.js"))) {
        throw new Error("Committed CAD preview bundle differs; run npm run build");
    }
} else if (!args.has("--test")) {
    await writeFile("public/model.js", modelOutput);
}
if (args.has("--test")) {
    await build({
        entryPoints: ["tests/receiver.test.ts"], bundle: true, platform: "node",
        format: "cjs", target: "node22", outfile: ".build/receiver.test.cjs",
    });
    execFileSync(process.execPath, ["--test", ".build/receiver.test.cjs"], { stdio: "inherit" });
}
