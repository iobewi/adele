import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TiltDisplay } from "./tilt";
import type { View } from "./receiver";

const display = new TiltDisplay();
const container = document.getElementById("attitude-viewport")!;
const canvas = document.getElementById("attitude-canvas") as HTMLCanvasElement;
const status = document.getElementById("attitude-model-status")!;
const sample = document.getElementById("attitude-model-time")!;
const scene = new THREE.Scene();
const root = new THREE.Group();
const camera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.001, 10);
let renderer: THREE.WebGLRenderer | null = null;
let controls: OrbitControls | null = null;
let ready = false, lost = false, failed = false, dirty = true, visible = true;
let lastPose = display.pose;
scene.background = new THREE.Color("#141d26");
scene.add(root);
root.visible = false;
scene.add(new THREE.HemisphereLight(0xffffff, 0x8293ab, 2.2));
const key = new THREE.DirectionalLight(0xffffff, 3.2);
key.position.set(0.4, 0.55, 0.6); scene.add(key);
const fill = new THREE.DirectionalLight(0x9ec8ff, 1.1);
fill.position.set(-0.2, 0.15, -0.4); scene.add(fill);
// Reference plane passes through the display axle origin: not a ground
// contact claim, and never translated according to simulated truth.
scene.add(new THREE.GridHelper(0.44, 11, 0x657889, 0x324252));
scene.add(new THREE.AxesHelper(0.075));

function label(text: string, tone: string) {
    if (status.textContent !== text) status.textContent = text;
    if (status.dataset.tone !== tone) status.dataset.tone = tone;
}
function presentation() {
    const usable = ready && !lost && !failed;
    const shown = usable && display.pose !== null;
    if (root.visible !== shown) { root.visible = shown; dirty = true; }
    canvas.hidden = lost || failed;
    canvas.classList.toggle("historical", shown && !display.live);
    const text = failed ? "3D unavailable" : lost ? "WebGL context lost"
        : !ready ? "Loading model…" : !shown ? "Unavailable"
        : display.live ? "Live tilt" : "Historical tilt";
    label(text, usable && shown && display.live ? "good" : "muted");
    const timestamp = shown ? "Source sample: " + (display.pose!.sampleTimeUs / 1e6).toFixed(6) + " s"
        : "No drawable sample";
    if (sample.textContent !== timestamp) sample.textContent = timestamp;
}
function unavailable(error: unknown) {
    failed = true; presentation();
    status.title = String(error);
}
function resize() {
    if (!renderer || lost || failed) return;
    const w = Math.max(1, container.clientWidth), h = Math.max(1, container.clientHeight);
    const aspect = w / h, half = 0.21 * Math.max(1, 1 / aspect);
    camera.left = -half * aspect; camera.right = half * aspect;
    camera.top = half; camera.bottom = -half; camera.updateProjectionMatrix();
    renderer.setSize(w, h, false); dirty = true;
}
export function updateAttitude(view: View) {
    display.update(view);
    if (lastPose !== display.pose) {
        lastPose = display.pose;
        if (lastPose) root.quaternion.set(...lastPose.rotation);
        dirty = true;
    }
    presentation();
}
export function renderAttitude() {
    if (!visible || !renderer || lost || failed || !dirty || renderer.getContext().isContextLost()) return;
    try {
        renderer.render(scene, camera);
        dirty = false;
    } catch (error) {
        unavailable(error); // rendering must never stop the telemetry loop
    }
}
export async function initAttitude() {
    try {
        renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
        renderer.setPixelRatio(1); // visual viewport resolution; avoid costly HiDPI supersampling
        renderer.outputColorSpace = THREE.SRGBColorSpace;
        canvas.addEventListener("webglcontextlost", event => {
            event.preventDefault(); lost = true; presentation();
        });
        canvas.addEventListener("webglcontextrestored", () => {
            lost = renderer!.getContext().isContextLost();
            presentation(); resize();
        });
        camera.position.set(0.35, 0.23, 0.4);
        controls = new OrbitControls(camera, canvas);
        controls.enablePan = false; controls.enableDamping = false;
        controls.minZoom = 0.65; controls.maxZoom = 4;
        controls.addEventListener("change", () => { dirty = true; });
        controls.update();
        new ResizeObserver(resize).observe(container);
        new IntersectionObserver(([entry]) => {
            visible = entry.isIntersecting; if (visible) dirty = true;
        }).observe(container);
        resize();
        const response = await fetch("/assets/adele.glb");
        if (!response.ok) throw Error("model HTTP " + response.status);
        const model = await new GLTFLoader().parseAsync(await response.arrayBuffer(), "");
        root.add(model.scene);
        // No wheel angle, translation or physical pose is applied.
        ready = true; dirty = true; presentation();
    } catch (error) {
        unavailable(error);
    }
}
