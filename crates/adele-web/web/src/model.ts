import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const status = document.getElementById("model-status")!;
const container = document.getElementById("model-viewport")!;
const canvas = document.getElementById("model-canvas") as HTMLCanvasElement;
const scene = new THREE.Scene();
scene.background = new THREE.Color("#141d26");
const camera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.001, 10);
const target = new THREE.Vector3(0, 0.025, 0);
const points = {
    iso: new THREE.Vector3(0.35, 0.23, 0.4),
    front: new THREE.Vector3(0.6, 0, 0),
    right: new THREE.Vector3(0, 0, 0.6),
    top: new THREE.Vector3(-0.00001, 0.6, 0),
};
const area = 0.32;
let renderer: THREE.WebGLRenderer;
let controls: OrbitControls;
const light = new THREE.HemisphereLight(0xffffff, 0x8293ab, 2.2);
scene.add(light);
const key = new THREE.DirectionalLight(0xffffff, 3.2);
key.position.set(0.4, 0.55, 0.6);
scene.add(key);
const fill = new THREE.DirectionalLight(0x9ec8ff, 1.1);
fill.position.set(-0.2, 0.15, -0.4);
scene.add(fill);
const grid = new THREE.GridHelper(0.4, 10, 0x657889, 0x324252);
grid.position.y = -0.045;
scene.add(grid);
const axes = new THREE.AxesHelper(0.075);
scene.add(axes);

function render() {
    renderer.render(scene, camera);
}

function resize() {
    const width = Math.max(1, container.clientWidth), height = Math.max(1, container.clientHeight);
    const aspect = width / height;
    const half = area / 2 * Math.max(1, 1 / aspect);
    camera.left = -half * aspect;
    camera.right = half * aspect;
    camera.top = half;
    camera.bottom = -half;
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
    render();
}

function view(name: keyof typeof points) {
    // Near the top pole, a tiny -X offset keeps OrbitControls' azimuth deterministic.
    // The camera is an inspection gauge, not an observed heading.
    camera.position.copy(target).add(points[name]);
    camera.zoom = 1;
    camera.updateProjectionMatrix();
    controls.target.copy(target);
    controls.update();
    render();
}

async function start() {
    try {
        renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false });
        renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
        renderer.outputColorSpace = THREE.SRGBColorSpace;
        controls = new OrbitControls(camera, canvas);
        controls.enableDamping = false;
        controls.enablePan = false;
        controls.minZoom = 0.65;
        controls.maxZoom = 4;
        controls.addEventListener("change", render);
        view("iso");
        const response = await fetch("/assets/adele.glb", { cache: "no-store" });
        if (!response.ok) throw Error("model HTTP " + response.status);
        const model = await new GLTFLoader().parseAsync(await response.arrayBuffer(), "");
        const objects = ["body", "wheel_left", "wheel_right"].map(name => {
            const object = model.scene.getObjectByName(name);
            if (!object) throw Error("missing model node " + name);
            return object;
        });
        scene.add(model.scene);
        for (const [i, id] of ["body-visible", "left-visible", "right-visible"].entries()) {
            const input = document.getElementById(id) as HTMLInputElement;
            input.disabled = false;
            input.addEventListener("change", () => { objects[i].visible = input.checked; render(); });
        }
        for (const name of Object.keys(points) as (keyof typeof points)[]) {
            const button = document.getElementById("view-" + name) as HTMLButtonElement;
            button.disabled = false;
            button.addEventListener("click", () => view(name));
        }
        new ResizeObserver(resize).observe(container);
        resize();
        status.textContent = "Loaded · 134,244 triangles · 3 independent nodes";
        status.dataset.state = "ready";
    } catch (error) {
        status.textContent = "3D preview unavailable: " + (error instanceof Error ? error.message : String(error));
        status.dataset.state = "error";
        canvas.hidden = true;
    }
}
void start();
