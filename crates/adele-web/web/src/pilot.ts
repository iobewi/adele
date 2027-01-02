import type { View } from "./receiver";

const byId = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;

// Proportional longitudinal input. Lateral input is intentionally unsupported
// by planar F6; no fake yaw or wheel differential is generated.
export function axis(value: number): number {
    const bounded = Math.max(-1, Math.min(1, value));
    return Math.abs(bounded) <= 0.1 ? 0 : Math.sign(bounded) * (Math.abs(bounded) - 0.1) / 0.9;
}
export function keyAxis(keys: ReadonlySet<string>): number {
    return Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown"));
}
type Command = {action:"drive",speed_mm_s:number} | {action:"push",force_mn:number} | {action:"restart"};

export class Pilot {
    private available = false;
    private token: string | null = null;
    private frame: View["frame"] = null;
    private enabled = false;
    private keys = new Set<string>();
    private pointer: number | null = null;
    private pointerAxis = 0;
    private pending = false;
    private sent = 0;
    private stopPending = false;
    private epoch: string | null = null;
    private readonly stick = byId("pilot-stick");

    constructor() {
        // Old read-only pages / browser fixtures have no command channel.
        if (!this.stick) return;
        void this.discover();
        byId<HTMLButtonElement>("pilot-pair").addEventListener("click", () => {
            this.token = byId<HTMLInputElement>("pilot-token").value.trim() || null;
            byId<HTMLInputElement>("pilot-token").value = "";
            byId("pilot-pairing").hidden = this.token !== null;
            this.message("Pairing token set; verified on first command.");
        });
        this.stick.addEventListener("pointerdown", e => {
            if (!this.enabled || this.pointer !== null) return;
            e.preventDefault();
            this.keys.clear();
            this.pointer = e.pointerId;
            this.stick.setPointerCapture(e.pointerId);
            this.move(e);
        });
        this.stick.addEventListener("pointermove", e => {
            if (e.pointerId === this.pointer) this.move(e);
        });
        for (const name of ["pointerup","pointercancel","lostpointercapture"] as const) {
            this.stick.addEventListener(name, e => {
                if (e.pointerId === this.pointer) this.cancel();
            });
        }
        window.addEventListener("keydown", e => {
            if (!this.enabled || e.altKey || e.ctrlKey || e.metaKey || e.shiftKey) return;
            if (e.target instanceof HTMLElement && e.target.closest("input,select,textarea,button,[contenteditable]")) return;
            if (!["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"," "].includes(e.key)) return;
            e.preventDefault();
            if (e.key === " ") { this.cancel(); return; }
            // Ignore keyboard autorepeat after a cancel until a fresh press.
            if (e.repeat || this.pointer !== null) return;
            if (e.key === "ArrowLeft" || e.key === "ArrowRight") {
                this.message("Steering unavailable in the planar F6 model.");
                return;
            }
            this.keys.add(e.key);
            this.draw();
            void this.tick();
        });
        window.addEventListener("keyup", e => {
            if (this.keys.delete(e.key)) {
                if (this.input() === 0) this.stopPending = true;
                this.draw();
                void this.tick();
            }
        });
        window.addEventListener("blur", () => this.cancel());
        window.addEventListener("pagehide", () => this.cancel());
        document.addEventListener("visibilitychange", () => { if (document.hidden) this.cancel(); });
        byId("pilot-stop").addEventListener("click", () => this.cancel());
        byId("pilot-speed").addEventListener("input", () => { this.draw(); void this.tick(); });
        for (const [id,sign] of [["pilot-push-back",-1],["pilot-push-forward",1]] as const) {
            byId(id).addEventListener("click", () => {
                if (this.enabled) void this.send({action:"push",force_mn:sign*Number(byId<HTMLSelectElement>("pilot-force").value)});
            });
        }
        byId("pilot-restart").addEventListener("click", () => { this.cancel(); void this.send({action:"restart"}); });
        window.setInterval(() => { void this.tick(); }, 70);
    }

    private async discover() {
        try {
            const response = await fetch("/api/bench",{cache:"no-store"});
            if (!response.ok) return;
            const data = await response.json();
            this.available = true;
            this.token = typeof data.token === "string" ? data.token : null;
            byId("pilot-pairing").hidden = this.token !== null;
        } catch { /* ordinary observer */ }
    }

    private move(e: PointerEvent) {
        const rect = this.stick.getBoundingClientRect();
        // Full deflection at 35% of the diameter; only longitudinal axis active.
        this.pointerAxis = axis((rect.top+rect.height/2-e.clientY)/(rect.height*0.35));
        this.draw();
        void this.tick();
    }

    private input() { return this.pointer === null ? keyAxis(this.keys) : this.pointerAxis; }
    private demand() { return Math.round(this.input()*Number(byId<HTMLInputElement>("pilot-speed").value)); }

    private draw() {
        const input = this.input();
        this.stick.setAttribute("aria-valuenow", String(Math.round(input*100)));
        byId("pilot-knob").style.transform = "translate(-50%, -50%) translateY(" + (-input*72) + "px)";
        byId("pilot-request").textContent = (this.demand()/1000).toFixed(3) + " m/s";
        byId("pilot-limit").textContent = (Number(byId<HTMLInputElement>("pilot-speed").value)/1000).toFixed(2) + " m/s";
    }

    private message(text: string) { byId("pilot-result").textContent = text; }

    cancel() {
        if (!this.stick) return;
        const active = this.input() !== 0 || this.sent !== 0 || this.pending;
        const id = this.pointer;
        this.pointer = null;
        this.pointerAxis = 0;
        this.keys.clear();
        if (id !== null && this.stick.hasPointerCapture(id)) this.stick.releasePointerCapture(id);
        if (active) this.stopPending = true;
        this.draw();
        void this.tick();
    }

    paint(view: View) {
        if (!this.stick) return;
        const simulated = this.available && view.frame?.source_kind === "simulated";
        byId("pilot-panel").hidden = !simulated;
        const epoch = view.frame?.stream_id ?? null;
        const enabled = simulated && this.token !== null && view.status === "valid" && view.live
            && view.frame?.run_state === "running" && view.frame.operation.state === "armed" && !document.hidden;
        if (epoch !== this.epoch || (this.enabled && !enabled)) this.cancel();
        this.epoch = epoch;
        this.frame = simulated ? view.frame : null;
        this.enabled = enabled;
        this.stick.setAttribute("aria-disabled", String(!enabled));
        for (const id of ["pilot-push-back","pilot-push-forward"])
            byId<HTMLButtonElement>(id).disabled = !enabled || this.pending;
        byId<HTMLButtonElement>("pilot-restart").disabled = !simulated || !this.token || !view.connected
            || view.frame?.run_state !== "ended" || this.pending;
    }

    private async tick() {
        if (this.pending || !this.frame || !this.token) return;
        const speed = this.enabled && !this.stopPending ? this.demand() : 0;
        if (speed === 0 && this.sent === 0 && !this.stopPending) return;
        await this.send({action:"drive",speed_mm_s:speed});
    }

    private async send(command: Command) {
        if (this.pending || !this.frame || !this.token) return;
        const epoch = this.frame.stream_id;
        this.pending = true;
        try {
            const response = await fetch("/api/bench",{
                method:"POST",headers:{"Content-Type":"application/json"},
                body:JSON.stringify({token:this.token,stream_id:epoch,command}),
                signal:AbortSignal.timeout(300),
            });
            if (!response.ok || !(await response.json()).applied) throw new Error("not applied");
            if (command.action === "drive") {
                this.sent = command.speed_mm_s;
                if (this.sent === 0) this.stopPending = false;
                this.message("Accepted speed request: "+(this.sent/1000).toFixed(3)+" m/s (not measured speed).");
            } else if (command.action === "push") this.message("Physical force started: "+command.force_mn/1000+" N, up to 100 ms.");
            else this.message("New simulation trial started.");
        } catch {
            if (command.action === "drive") {
                // A failed command does not keep a held input alive.
                const id = this.pointer;
                this.keys.clear(); this.pointerAxis=0; this.pointer=null; this.stopPending=false; this.sent=0;
                if (id !== null && this.stick.hasPointerCapture(id)) this.stick.releasePointerCapture(id);
                this.draw();
            }
            this.message("Command not confirmed. Motion lease expires automatically.");
        } finally {
            this.pending = false;
            if (this.stopPending) void this.tick();
        }
    }
}
