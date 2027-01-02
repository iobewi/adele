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
// A brief display interruption may retain an existing gesture, but may
// neither begin nor renew a drive until telemetry is live again.
export function retainGesture(view: View, elapsedMs: number): boolean {
    return view.connected && view.error === null && elapsedMs <= 400
        && view.frame?.run_state === "running" && view.frame.operation.state === "armed"
        && view.frame.attitude.state === "valid"
        && ["transport_delayed","transport_stale","clock_unavailable","source_frozen"].includes(view.status);
}
type Command = {action:"drive",speed_mm_s:number,begin:boolean} | {action:"stop"} | {action:"push",force_mn:number} | {action:"restart"};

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
    private explicitStop = false;
    private begin = false;
    private stopping = false;
    private paused = false;
    private transientSince: number | null = null;
    private restartRequested: string | null = null;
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
            if (!this.enabled || this.pointer !== null || this.explicitStop || this.stopping) return;
            e.preventDefault();
            this.keys.clear();
            this.begin = this.sent === 0;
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
            if (e.altKey || e.ctrlKey || e.metaKey || e.shiftKey) return;
            if (e.target instanceof HTMLElement && e.target.closest("input:not([type=range]),select,textarea,[contenteditable]")) return;
            if (!["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"," "].includes(e.key)) return;
            if (e.key === " ") { e.preventDefault(); if (!e.repeat) this.stop(); return; }
            if (!this.enabled || this.explicitStop || this.stopping) return;
            e.preventDefault();
            // Ignore keyboard autorepeat after a cancel until a fresh press.
            if (e.repeat || this.pointer !== null) return;
            if (e.key === "ArrowLeft" || e.key === "ArrowRight") {
                this.message("Steering unavailable in the planar F6 model.");
                return;
            }
            if (this.keys.size === 0 && this.sent === 0) this.begin = true;
            this.keys.add(e.key);
            this.draw();
            void this.tick();
        });
        window.addEventListener("keyup", e => {
            if (this.keys.delete(e.key)) {
                if (this.input() === 0) { this.stopPending = true; this.begin = this.keys.size > 0; }
                this.draw();
                void this.tick();
            }
        });
        window.addEventListener("blur", () => this.cancel());
        window.addEventListener("pagehide", () => this.cancel());
        document.addEventListener("visibilitychange", () => { if (document.hidden) this.cancel(); });
        byId("pilot-stop").addEventListener("click", () => this.stop());
        byId("pilot-speed").addEventListener("input", () => { this.draw(); void this.tick(); });
        for (const [id,sign] of [["pilot-push-back",-1],["pilot-push-forward",1]] as const) {
            byId(id).addEventListener("click", () => {
                if (this.enabled) void this.send({action:"push",force_mn:sign*Number(byId<HTMLSelectElement>("pilot-force").value)});
            });
        }
        byId("pilot-restart").addEventListener("click", () => { this.clearInput(); void this.send({action:"restart"}); });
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

    private clearInput() {
        const id = this.pointer;
        this.pointer = null;
        this.pointerAxis = 0;
        this.keys.clear();
        this.begin = false;
        if (id !== null && this.stick.hasPointerCapture(id)) this.stick.releasePointerCapture(id);
        this.draw();
    }

    private canStop() {
        return this.frame?.run_state === "running" && this.frame.operation.state === "armed" && this.token !== null;
    }

    private stop() {
        if (!this.canStop()) return;
        this.clearInput();
        this.stopPending = false;
        this.explicitStop = true;
        void this.tick();
    }

    cancel() {
        if (!this.stick) return;
        const active = this.input() !== 0 || this.sent !== 0;
        this.clearInput();
        if (active && this.canStop()) this.stopPending = true;
        void this.tick();
    }

    paint(view: View) {
        if (!this.stick) return;
        const simulated = this.available && view.frame?.source_kind === "simulated";
        byId("pilot-panel").hidden = !simulated;
        const epoch = view.frame?.stream_id ?? null;
        const changed = epoch !== this.epoch;
        this.epoch = epoch;
        this.frame = simulated ? view.frame : null;
        if (this.restartRequested !== null && epoch !== this.restartRequested
            && simulated && view.connected && view.frame?.run_state === "running") {
            this.restartRequested = null;
            this.message("New running simulation trial observed.");
        }
        const enabled = simulated && this.token !== null && view.status === "valid" && view.live
            && view.frame?.run_state === "running" && view.frame.operation.state === "armed" && !document.hidden;
        if (enabled || changed) this.transientSince = null;
        else this.transientSince ??= performance.now();
        this.paused = !changed && !enabled && !document.hidden && simulated && this.token !== null
            && (this.pointer !== null || this.keys.size > 0)
            && retainGesture(view, performance.now() - (this.transientSince ?? performance.now()));
        this.enabled = enabled;
        if (changed || !this.canStop()) {
            this.clearInput();
            this.sent = 0;
            this.stopPending = false;
            this.explicitStop = false;
        } else if (!enabled && !this.paused && !this.stopping && (this.pointer !== null || this.keys.size > 0 || this.sent !== 0)) {
            this.cancel();
        }
        this.stick.setAttribute("aria-disabled", String(!enabled));
        byId<HTMLButtonElement>("pilot-stop").disabled = !this.canStop();
        for (const id of ["pilot-push-back","pilot-push-forward"])
            byId<HTMLButtonElement>(id).disabled = !enabled || this.pending;
        byId<HTMLButtonElement>("pilot-restart").disabled = !simulated || !this.token || !view.connected
            || view.frame?.run_state !== "ended" || this.pending;
    }

    private async tick() {
        if (this.pending || !this.canStop()) return;
        if (this.explicitStop) {
            this.explicitStop = false;
            this.stopping = true;
            await this.send({action:"stop"});
            this.stopping = false;
            return;
        }
        if (this.paused && !this.stopPending) return;
        const speed = this.enabled && !this.stopPending ? this.demand() : 0;
        if (speed === 0 && this.sent === 0 && !this.stopPending) return;
        const begin = this.begin && speed !== 0;
        if (speed !== 0) this.begin = false;
        await this.send({action:"drive",speed_mm_s:speed,begin});
    }

    private async send(command: Command) {
        if (this.pending || !this.frame || !this.token) return;
        const epoch = this.frame.stream_id;
        this.pending = true;
        if (command.action === "restart") this.restartRequested = epoch;
        try {
            const request = () => fetch("/api/bench",{
                method:"POST",headers:{"Content-Type":"application/json"},
                body:JSON.stringify({token:this.token,stream_id:epoch,command}),
                // Host deadline remains 250 ms; this is only time allowed
                // for the browser to receive the acknowledgment.
                signal:AbortSignal.timeout(command.action === "drive" && command.speed_mm_s !== 0 ? 400 : 600),
            });
            let response = await request();
            // The one-item host queue can conflict with a concurrent
            // heartbeat. Retry explicit STOP only, never a drive.
            for (let retry=0; command.action === "stop" && response.status===409
                && retry<2 && epoch===this.epoch && this.canStop(); retry++) {
                await new Promise(resolve=>window.setTimeout(resolve,35));
                if (epoch!==this.epoch || !this.canStop()) return;
                response = await request();
            }
            if (!response.ok || !(await response.json()).applied) throw new Error("not applied");
            if (command.action !== "restart" && epoch !== this.epoch) return;
            if (command.action === "stop") {
                this.sent = 0;
                this.stopPending = false;
                this.message("Accepted speed request: 0.000 m/s (braking requested).");
            } else if (command.action === "drive") {
                this.sent = command.speed_mm_s;
                if (this.sent === 0) {
                    this.stopPending = false;
                    // A held stick crossing the dead zone may start anew.
                    this.begin = this.pointer !== null || this.keys.size > 0;
                }
                this.message("Accepted speed request: "+(this.sent/1000).toFixed(3)+" m/s (not measured speed).");
            } else if (command.action === "push") this.message("Physical force started: "+command.force_mn/1000+" N, up to 100 ms.");
            else this.message("New simulation trial started.");
        } catch {
            if (epoch !== this.epoch) {
                return;
            }
            if (command.action === "drive") {
                // A failed command does not keep a held input alive.
                this.clearInput(); this.stopPending=false; this.sent=0;
            }
            this.message(command.action === "restart"
                ? "Restart not yet confirmed; waiting for a new running trial."
                : "Command not confirmed. Motion lease expires automatically.");
        } finally {
            this.pending = false;
            if (this.stopPending || this.explicitStop) void this.tick();
        }
    }
}
