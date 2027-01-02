import { axis, keyAxis, retainGesture } from "../src/pilot";
import { metricStep } from "../src/motion-view";
import { Quaternion, Vector3 } from "three";
import { tiltRotation, TiltDisplay } from "../src/tilt";
import { PlotHistory, MAX_POINTS, HISTORY_US } from "../src/history";
import { describeObservations } from "../src/observations";
import { shouldReconnect } from "../src/reconnect";
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { Receiver, type Status } from "../src/receiver";
import { HostTime } from "../src/clock";
import { decodeState, decodeTimed, decodeClock, type Frame } from "../src/state";
import { parseStrict, MAX_STATE_BYTES, MAX_TIMED_BYTES } from "../src/lexical";

const example = readFileSync("../../../docs/gui-design.md", "utf8").split("```json\n")[1].split("```")[0];
const frame = (): Frame => JSON.parse(example);
const wire = (state: Frame, published_us = 0, clock_id = "h1") => JSON.stringify({
    transport_version: 1, clock_id, published_us, state,
});
const advance = (f: Frame, delta = 100) => {
    f.sequence++;
    f.time_us += delta;
};
function fresh(): Receiver {
    const r = new Receiver();
    r.open(0);
    r.clock.observe({ clock_id: "h1", host_time_us: 0 }, 0, 0);
    return r;
}
function live(r: Receiver, f = frame()) {
    assert(r.receive(wire(f), 0));
    advance(f);
    assert(r.receive(wire(f), 1));
    return f;
}
function raw(t: number) {
    return { sample_time_us: t, specific_force_ug: { status: "available", value: [0, 0, 1_000_000] },
        angular_velocity_mdeg_s: { status: "missing", value: null } } as Frame["acquisition"];
}
function terminal(f: Frame) {
    f.run_state = "ended";
    f.end_reason = "protection";
    f.operation = { state: "inhibited", stop_reason: "watchdog" };
}

test("lexical gate rejects duplicates, escaped duplicates, nonintegers and unsafe integers before conversion", () => {
    assert.equal(decodeState(example).source_kind, "simulated");
    for (const token of ["1.0", "1e0", "-0", "01", "+1", "9007199254740991.1", "9007199254740992", "-9007199254740992", "NaN", "Infinity"]) {
        assert.throws(() => decodeState(example.replace('"version": 1', '"version": ' + token)), token);
    }
    for (const bad of ['{"a":1,"a":2}', '{"a":1,"\\u0061":2}', '[1,]', '{"x":1,}', '{"x":"\\q"}', "[1 2]", "true false", " ".repeat(MAX_STATE_BYTES + 1)]) {
        assert.throws(() => parseStrict(bad, MAX_STATE_BYTES), bad.slice(0, 80));
    }
    assert.equal(parseStrict("[-9007199254740991,9007199254740991]", MAX_STATE_BYTES).value instanceof Array, true);
    assert.throws(() => parseStrict("[".repeat(65) + "0" + "]".repeat(65), MAX_STATE_BYTES));
});

test("timed envelope exact keys and budget, no physical truth or unsupported versions", () => {
    const f = frame();
    assert.equal(decodeTimed(wire(f)).state.time_us, f.time_us);
    for (const bad of [wire(f).replace('"transport_version":1', '"transport_version":2'),
        wire(f).replace('"published_us":0', '"published_us":-1'),
        wire(f).replace('"clock_id":"h1"', '"clock_id":"h1\\n"'),
        wire(f).replace('"state":', '"extra":0,"state":'),
        wire(f).replace('"state":', '"state":null,"state":'),
        wire(f).replace('"version":1', '"version":1,"truth":3'),
        wire(f).replace('"version":1', '"version":2'),
        " ".repeat(MAX_TIMED_BYTES + 1)]) assert.throws(() => decodeTimed(bad));
    const padded = JSON.stringify(f).replace("{", "{" + " ".repeat(MAX_STATE_BYTES - JSON.stringify(f).length + 1));
    assert.throws(() => decodeTimed('{"transport_version":1,"clock_id":"h1","published_us":0,"state":' + padded + "}"));
    assert.throws(() => decodeClock('{"clock_id":"h1","host_time_us":1e3}'));
});

test("projection consistency with hemisphere, singularity, scores, pitch and rate", () => {
    const bad: ((f: Frame) => void)[] = [
        f => { f.attitude.up_q30 = [0, 0, 0]; },
        f => { f.attitude.upright_hemisphere = false; },
        f => { f.attitude.pitch_mdeg = 3; },
        f => { f.attitude.pitch_rate_mdeg_s = -3; },
        f => { f.attitude.pitch_mdeg = f.attitude.pitch_rate_mdeg_s = null; },
        f => { f.attitude.raw_score_q16 = 0; f.attitude.effective_score_q16 = 0; f.attitude.reference_ready = false; },
        f => { f.attitude.raw_score_q16 = 40000; },
        f => { f.attitude.sample_time_us = f.time_us + 1; },
        f => { f.attitude.state = "gyro_only"; f.attitude.reference_ready = false; },
    ];
    bad.forEach(change => { const f = frame(); change(f); assert.throws(() => decodeState(JSON.stringify(f))); });
    const recovery = frame();
    recovery.attitude.effective_score_q16 = 0;
    recovery.attitude.reference_ready = false;
    assert.equal(decodeState(JSON.stringify(recovery)).attitude.state, "valid");
    for (const sign of [-1, 1]) {
        const f = frame();
        f.attitude.up_q30 = [sign * 2 ** 30, 0, 0];
        f.attitude.pitch_mdeg = f.attitude.pitch_rate_mdeg_s = null;
        assert.equal(decodeState(JSON.stringify(f)).attitude.pitch_mdeg, null);
        f.attitude.pitch_mdeg = -sign * 90000;
        f.attitude.pitch_rate_mdeg_s = 0;
        assert.throws(() => decodeState(JSON.stringify(f)));
    }
});

test("initial observation and reconnect cache cannot become live before actual progress", () => {
    const r = fresh(), f = frame();
    assert.equal(r.view(0).status, "unavailable");
    assert(r.receive(wire(f), 0));
    assert.equal(r.view(0).status, "awaiting_progress");
    f.sequence++;
    assert(r.receive(wire(f), 1));
    assert.equal(r.view(1).status, "awaiting_progress");
    advance(f);
    assert(r.receive(wire(f), 2));
    assert.equal(r.view(2).status, "valid");
    r.close();
    assert.equal(r.view(3).status, "disconnected");
    r.open(4);
    assert.equal(r.view(4).frame, null);
    f.stream_id = "reconnected"; f.sequence = 0;
    assert(r.receive(wire(f), 4));
    assert.equal(r.view(4).status, "awaiting_progress");
    assert(!r.view(4).live);
});

test("source age 7000/7001 us and timer 500/501 ms boundaries", () => {
    const r = fresh(), f = frame();
    f.attitude.sample_time_us = f.time_us - 7000;
    assert(r.receive(wire(f), 0));
    advance(f, 1);
    f.attitude.sample_time_us!++;
    assert(r.receive(wire(f, 1000), 1));
    assert.equal(r.view(1).status, "valid");
    advance(f, 1);
    assert(r.receive(wire(f, 2000), 2));
    assert.equal(r.view(2).status, "stale");
    const frozen = fresh(), g = live(frozen);
    g.sequence++;
    assert(frozen.receive(wire(g, 500000), 501));
    assert.notEqual(frozen.view(501).status, "source_frozen");
    assert.equal(frozen.view(502).status, "source_frozen");
    assert.equal(frozen.view(1001).status, "source_frozen");
    assert.equal(frozen.view(1002).status, "transport_stale");
    const empty = fresh();
    assert.equal(empty.view(500).status, "unavailable");
    assert.equal(empty.view(501).status, "transport_stale");
});

test("60 seconds of repeated running time cannot renew source validity; strict progress recovers", () => {
    const r = fresh(), f = live(r);
    for (let t = 20; t <= 60_000; t += 20) {
        f.sequence++;
        assert(r.receive(wire(f, t * 1000), t));
        if (t > 501) assert.equal(r.view(t).status, "source_frozen");
    }
    advance(f);
    r.clock.observe({ clock_id: "h1", host_time_us: 60_001_000 }, 60_001, 60_001);
    assert(r.receive(wire(f, 60_001_000), 60_001));
    assert.equal(r.view(60_001).status, "valid");
});

test("conservative host age bound rejects delayed stream even when source and arrivals progress", () => {
    const r = fresh(), f = frame();
    assert(r.receive(wire(f, 900000), 900));
    advance(f);
    assert(r.receive(wire(f, 902000), 1000));
    assert.equal(r.view(1000).delayMs, 100);
    assert.equal(r.view(1000).status, "valid");
    assert.equal(r.view(1000.001).status, "transport_delayed");
    advance(f);
    assert(r.receive(wire(f, 903000), 1030));
    assert.equal(r.view(1030).status, "transport_delayed");
    advance(f);
    assert(r.receive(wire(f, 1040000), 1040));
    assert.equal(r.view(1040).status, "valid");
    r.clock.reset();
    assert.equal(r.view(1040).status, "clock_unavailable");
});

test("clock uncertainty uses upper round-trip bound and expiration", () => {
    const c = new HostTime();
    assert(c.observe({ clock_id: "a", host_time_us: 1000000 }, 20, 40));
    // True host/browser epoch offset is unknown; no midpoint is assumed.
    assert(Math.abs(c.upperAgeMs("a", 990000, 40)! - 31.02) < 1e-9);
    assert.equal(c.upperAgeMs("b", 990000, 40), null);
    assert.equal(c.upperAgeMs("a", 999999999, 40), null);
    assert.equal(c.upperAgeMs("a", 990000, 2541), null);
    assert(!c.observe({ clock_id: "a", host_time_us: 0 }, 50, 49));
    assert(!c.observe({ clock_id: "a", host_time_us: 0 }, 0, 1001));
    assert(!c.observe({ clock_id: "a", host_time_us: 999999 }, 41, 42));
    assert.equal(c.upperAgeMs("a", 990000, 42), null);
});

test("late raw delivery does not mask clock regression fault, null retains high-water", () => {
    const r = fresh(), f = frame();
    f.acquisition = raw(461538);
    assert(r.receive(wire(f), 0));
    advance(f);
    f.attitude.state = "invalid";
    f.attitude.fault = "clock_regression";
    f.attitude.reference_ready = false;
    f.operation = { state: "inhibited", stop_reason: "estimator_fault" };
    f.acquisition = raw(454326);
    assert(r.receive(wire(f, 1000), 1));
    assert.equal(r.view(1).status, "inhibited");
    assert.equal(r.view(1).acquisition, "out_of_sequence");
    assert.equal(r.view(1).frame?.attitude.fault, "clock_regression");
    for (const t of [454326, f.time_us + 1, null, 454326, 461538]) {
        f.sequence++;
        f.acquisition = t === null ? null : raw(t);
        assert(r.receive(wire(f, 1000), 2));
        assert.equal(r.view(2).acquisition, t === null ? "unavailable" : t === 461538 ? "stale" : "out_of_sequence");
    }
});

test("optional wheel geometry change suspends interpretation until epoch change", () => {
    const r = fresh(), f = frame();
    f.wheels = { sample_time_us: f.time_us, track_width_um: 100000,
        left: { emitted_steps: 30, radius_um: 50000, steps_per_revolution: 200 },
        right: { emitted_steps: -30, radius_um: 50000, steps_per_revolution: 200 } };
    assert(r.receive(wire(f), 0));
    assert.equal(r.view(0).wheels, "available");
    advance(f);
    f.wheels.left.radius_um++;
    assert(r.receive(wire(f), 1));
    assert.equal(r.view(1).wheels, "geometry_changed");
    const wheels = f.wheels;
    f.wheels = null; f.sequence++;
    assert(r.receive(wire(f), 2));
    f.wheels = wheels; f.sequence++;
    assert(r.receive(wire(f), 3));
    assert.equal(r.view(3).wheels, "geometry_changed");
    f.stream_id = "new"; f.sequence = 0;
    assert(r.receive(wire(f), 4));
    assert.equal(r.view(4).wheels, "available");
});

test("reject frame ordering violations without renewing timers or changing retained state", () => {
    for (const alter of [
        (f: Frame) => { f.sequence--; }, (f: Frame) => { f.time_us -= 200; },
        (f: Frame) => { f.source_kind = "real"; }, (f: Frame) => { f.attitude.raw_score_q16--; f.attitude.effective_score_q16--; },
        (f: Frame) => { f.attitude.sample_time_us!--; }, (f: Frame) => { f.stream_id = "new"; },
    ]) {
        const r = fresh(), f = live(r); const prior = r.view(1).frame;
        advance(f); alter(f);
        assert(!r.receive(wire(f), 400));
        assert.equal(r.view(400).status, "data_error");
        assert.deepEqual(r.view(400).frame, prior);
        assert.equal(r.view(502).status, "transport_stale");
    }
    const r = fresh(), f = live(r);
    advance(f); assert(!r.receive(wire(f, 0, "other"), 2));
    assert(!r.receive(new ArrayBuffer(4), 3));
    f.stream_id = "new"; f.sequence = 0;
    assert(r.receive(wire(f), 4));
    f.stream_id = "session_01";
    assert(!r.receive(wire(f), 5));
});

test("terminal heartbeats, precedence and real pause rejection", () => {
    const r = fresh(), f = live(r);
    advance(f); terminal(f);
    assert(r.receive(wire(f, 2000), 2));
    assert.equal(r.view(2).status, "inhibited");
    f.sequence++;
    assert(r.receive(wire(f, 202000), 202));
    assert.equal(r.view(202).frame?.end_reason, "protection");
    f.sequence++; f.time_us++;
    assert(!r.receive(wire(f, 203000), 203));
    assert.equal(r.view(203).status, "data_error");
    assert.equal(r.view(203).frame?.operation.stop_reason, "watchdog");
    r.close(); assert.equal(r.view(204).status, "disconnected");
    assert.equal(r.view(204).frame?.end_reason, "protection");
    const other = fresh(), g = frame();
    g.source_kind = "real"; g.run_state = "paused";
    assert(!other.receive(wire(g), 0));
});

test("source-neutral estimator, pause/resume and GyroOnly degradation", () => {
    for (const kind of ["real", "simulated", "replay"] as const) {
        const r = fresh(), f = frame(); f.source_kind = kind;
        live(r, f);
        assert.equal(r.view(1).status, "valid");
        advance(f);
        f.attitude.state = "gyro_only"; f.attitude.reference_ready = false;
        f.attitude.effective_score_q16 = 0; f.attitude.sample_time_us!++;
        assert(r.receive(wire(f, 2000), 2));
        assert.equal(r.view(2).status, "degraded");
        if (kind !== "real") {
            f.sequence++; f.run_state = "paused";
            assert(r.receive(wire(f, 3000), 3));
            assert.equal(r.view(3).status, "paused");
            f.sequence++; f.run_state = "running";
            assert(r.receive(wire(f, 4000), 4));
            assert.equal(r.view(4).status, "awaiting_progress");
            advance(f);
            assert(r.receive(wire(f, 5000), 5));
            assert.equal(r.view(5).status, "degraded");
        }
    }
});

test("fault, lifecycle, clock and stale display priority", () => {
    const cases: Array<[Status, (f: Frame) => void]> = [
        ["inhibited", f => { f.operation = { state: "inhibited", stop_reason: "watchdog" }; f.run_state = "paused"; }],
        ["invalid", f => { f.attitude.state = "invalid"; f.attitude.fault = "clock_regression"; f.attitude.reference_ready = false; f.run_state = "paused"; }],
        ["ended", f => { f.run_state = "ended"; f.end_reason = "completed"; }],
        ["paused", f => { f.run_state = "paused"; }],
    ];
    for (const [status, mutate] of cases) {
        const r = fresh(), f = frame(); mutate(f);
        assert(r.receive(wire(f), 0));
        assert.equal(r.view(0).status, status);
        assert.equal(r.view(501).status, "transport_stale");
    }
});

test("source frozen outranks an observed inhibition but never erases its reason", () => {
    const r = fresh(), f = live(r);
    f.operation = { state: "inhibited", stop_reason: "watchdog" };
    f.sequence++;
    assert(r.receive(wire(f, 502000), 502));
    assert.equal(r.view(502).status, "source_frozen");
    assert.equal(r.view(502).frame?.operation.stop_reason, "watchdog");
    assert(!r.view(502).live);
});

test("host stamp regression cannot refresh a valid arrival", () => {
    const r = fresh(), f = frame();
    assert(r.receive(wire(f, 1000), 1));
    advance(f);
    assert(r.receive(wire(f, 2000), 2));
    advance(f);
    assert(!r.receive(wire(f, 1999), 200));
    assert.equal(r.view(200).status, "data_error");
    assert.equal(r.view(503).status, "transport_stale");
});

test("optional observations distinguish measurement quality and independent freshness", () => {
    const r = fresh(), f = frame();
    f.acquisition = raw(f.time_us);
    f.wheels = { sample_time_us: f.time_us, track_width_um: 100000,
        left: { emitted_steps: 0, radius_um: 50000, steps_per_revolution: 200 },
        right: { emitted_steps: 0, radius_um: 50000, steps_per_revolution: 200 } };
    const first = live(r, f);
    const v = r.view(1);
    assert.equal(describeObservations(v).raw, "Current · 1/2 measurements reported available");
    assert.equal(describeObservations(v).gyro, "Current · missing");
    assert.equal(describeObservations(v).wheels, "Current");
    assert.match(describeObservations(v).rawTime, /age at capture 0.100 ms$/);
    for (const status of ["missing", "saturated", "invalid"] as const) {
        const copy = structuredClone(v);
        copy.frame!.acquisition!.specific_force_ug = { status, value: null };
        assert.equal(describeObservations(copy).raw, "Current · 0/2 measurements reported available");
        assert.equal(describeObservations(copy).accel, "Current · " + status);
    }
    for (const change of [
        { connected: false }, { progressed: false }, { error: "bad" },
        { arrivalAgeMs: 501 }, { progressAgeMs: 501 }, { delayMs: 100.001 }, { delayMs: null },
    ]) {
        const h = describeObservations({ ...v, ...change });
        assert.match(h.raw, /^Historical/);
        assert.equal(h.wheels, "Historical");
    }
    for (const run_state of ["paused", "ended"] as const) {
        const d = describeObservations({ ...v, frame: { ...first, run_state } });
        assert.match(d.raw, /^Historical/);
        assert.equal(d.wheels, "Historical");
    }
    assert.equal(describeObservations({ ...v, delayMs: 100, arrivalAgeMs: 500, progressAgeMs: 500 }).wheels, "Current");
    assert.equal(describeObservations({ ...v, status: "inhibited", live: false }).wheels, "Current");
    assert.equal(describeObservations({ ...v, status: "invalid", live: false }).accel, "Current · available");
    for (const status of ["stale", "out_of_sequence", "geometry_changed"] as const) {
        const d = describeObservations({ ...v, acquisition: status, wheels: status });
        assert.match(d.raw, /^Unusable/);
        assert.match(d.wheels, /^Unusable/);
    }
    assert.equal(describeObservations({ ...v, frame: { ...first, acquisition: null, wheels: null },
        acquisition: "unavailable", wheels: "unavailable" }).raw, "Unavailable");
    r.close();
    assert.match(describeObservations(r.view(2)).raw, /^Historical/);
});

test("reconnect only on closed or silent transport, never source or estimator issues", () => {
    const statuses: Status[] = ["disconnected", "transport_stale", "data_error", "unavailable",
        "source_frozen", "inhibited", "invalid", "ended", "paused", "uninitialized",
        "initializing", "stale", "awaiting_progress", "clock_unavailable", "transport_delayed", "degraded", "valid"];
    for (const status of statuses) {
        assert.equal(shouldReconnect(status, "open", false), status === "transport_stale");
        assert.equal(shouldReconnect(status, "closed", false), true);
        assert.equal(shouldReconnect(status, "other", false), false);
        assert.equal(shouldReconnect(status, "open", true), false);
        assert.equal(shouldReconnect(status, "closed", true), false);
    }
});

test("chart history uses accepted timestamps, independent measurement quality, gaps and epochs", () => {
    const r = fresh(), f = frame(), history = new PlotHistory();
    f.acquisition = raw(f.time_us);
    live(r, f);
    const v = r.view(1);
    history.record(v);
    history.record(v);
    assert.equal(history.series.pitch.points.length, 1);
    assert.equal(history.series.pitch.points[0].time, f.attitude.sample_time_us);
    assert.deepEqual(history.series.accel.points[0].values, [0, 0, 1]);
    assert.equal(history.series.gyro.points.length, 0);
    history.record({ ...v, live: false, status: "invalid" });
    const newView = structuredClone(v);
    newView.frame!.time_us += 1000;
    newView.frame!.attitude.sample_time_us! += 1000;
    newView.frame!.acquisition!.sample_time_us += 1000;
    history.record(newView);
    assert.equal(history.series.pitch.points.at(-1)!.gap, true);
    assert.equal(history.series.accel.points.at(-1)!.gap, false);
    history.record({ ...newView, connected: false, live: false });
    const later = structuredClone(newView);
    later.frame!.time_us += 1000;
    later.frame!.attitude.sample_time_us! += 1000;
    later.frame!.acquisition!.sample_time_us += 1000;
    history.record(later);
    assert.equal(history.series.accel.points.at(-1)!.gap, true);
    later.frame!.stream_id = "new_epoch";
    history.record(later);
    assert.equal(history.series.pitch.points.length, 1);
    assert.equal(history.epoch, "new_epoch");
});

test("wheel plots contain emitted STEP rate and relative commanded rotation, not displacement", () => {
    const r = fresh(), f = frame(), history = new PlotHistory();
    live(r, f);
    const v = r.view(1);
    v.frame!.wheels = { sample_time_us: f.time_us, track_width_um: 100000,
        left: { emitted_steps: 100, radius_um: 50000, steps_per_revolution: 200 },
        right: { emitted_steps: -100, radius_um: 50000, steps_per_revolution: 200 } };
    v.wheels = "available";
    history.record(v);
    assert.equal(history.series.wheelRate.points.length, 0);
    assert.deepEqual(history.series.wheelAngle.points[0].values, [0, 0]);
    const next = structuredClone(v);
    next.frame!.wheels!.sample_time_us += 10000;
    next.frame!.time_us += 10000;
    next.frame!.wheels!.left.emitted_steps += 2;
    next.frame!.wheels!.right.emitted_steps -= 3;
    history.record(next);
    assert.deepEqual(history.series.wheelRate.points[0].values, [200, -300]);
    assert(Math.abs(history.series.wheelAngle.points[1].values[0]! - 2 * Math.PI / 100) < 1e-12);
    history.record({ ...next, wheels: "geometry_changed" });
    next.frame!.wheels!.sample_time_us += 10000;
    next.frame!.time_us += 10000;
    history.record(next);
    assert.equal(history.series.wheelRate.points.length, 1);
    assert.deepEqual(history.series.wheelAngle.points.at(-1)!.values, [0, 0]);
    assert.equal(history.series.wheelAngle.points.at(-1)!.gap, true);
});

test("chart retention is bounded by both time and count; delayed samples are not live", () => {
    const r = fresh(), f = frame(), history = new PlotHistory();
    live(r, f);
    const v = r.view(1);
    for (let i = 0; i < MAX_POINTS + 20; i++) {
        v.frame!.time_us += 1;
        v.frame!.attitude.sample_time_us! += 1;
        history.record(v);
    }
    assert.equal(history.series.pitch.points.length, MAX_POINTS);
    v.frame!.time_us += HISTORY_US + 1;
    v.frame!.attitude.sample_time_us! += HISTORY_US + 1;
    history.record({ ...v, status: "transport_delayed", live: false, delayMs: 125 });
    assert.equal(history.series.pitch.points.length, 0);
    assert.deepEqual(history.series.delay.points.at(-1)!.values, [125]);
});

test("3D tilt maps Q30 body up to scene up with exact antipodal gauge", () => {
    const Q = 2 ** 30;
    for (const dir of [[0,0,1], [0,0,-1], [1,0,0], [-1,0,0], [0,1,0], [0,-1,0],
        [1/Q,0,-1], [-1/Q,0,-1], [0,1/Q,-1], [0,-1/Q,-1], [0.3,-0.4,0.5]]) {
        const norm = Math.hypot(...dir);
        const up = dir.map(v => Math.round(v / norm * Q));
        const q = tiltRotation(up)!;
        assert(q);
        assert(Math.abs(Math.hypot(...q) - 1) < 1e-14);
        // Independent quaternion action using cross products.
        const [x,y,z] = up.map(v => v / Math.hypot(...up));
        const rotated = new Vector3(x,z,-y).applyQuaternion(new Quaternion(...q));
        assert(rotated.distanceTo(new Vector3(0,1,0)) < 1e-14);
        assert.equal(q[1], 0);
    }
    assert.deepEqual(tiltRotation([0,0,-Q]), [1,0,0,0]);
    assert.deepEqual(tiltRotation([0,0,Q]), [0,0,0,1]);
    for (const pitch of [-179,-90,-30,30,90,179]) {
        const angle = pitch * Math.PI / 180;
        const q = tiltRotation([Math.round(-Q*Math.sin(angle)),0,Math.round(Q*Math.cos(angle))])!;
        assert(Math.abs(q[2] + Math.sin(angle/2)) < 1e-9);
        assert(Math.abs(q[3] - Math.cos(angle/2)) < 1e-9);
    }
    for (const invalid of [[0,0,0],[0,0,1], [NaN,0,Q], [Infinity,0,Q], [0,Q*2,0]])
        assert.equal(tiltRotation(invalid), null);
});

test("3D pose follows only live receiver observations, freezes on fault, clears on new stream", () => {
    const r = fresh(), f = live(r), state = new TiltDisplay();
    const view = r.view(1);
    state.update(view);
    assert.equal(state.live, true); assert(state.pose);
    const previous = state.pose;
    state.update({ ...view, live: false, status: "inhibited", frame: {
        ...view.frame!, attitude: { ...view.frame!.attitude, sample_time_us: f.time_us, up_q30: [0, 0, -(2**30)] },
    } });
    assert.equal(state.pose, previous); assert.equal(state.live, false);
    state.update({ ...view, live: false, frame: { ...view.frame!, stream_id: "new" } });
    assert.equal(state.pose, null);
    state.update({ ...view, live: false, frame: null });
    assert.equal(state.pose, null);
    state.update(view);
    assert(state.pose); assert(state.live);
});

test("GUI-06 observation readout preserves raw sensor axes, signed counts and source geometry", () => {
    const r = fresh(), f = frame();
    f.acquisition = { sample_time_us: f.time_us,
        specific_force_ug: { status: "available", value: [-500000, 1250000, 1000000] },
        angular_velocity_mdeg_s: { status: "available", value: [1500, -2500, 0] } };
    f.wheels = { sample_time_us: f.time_us, track_width_um: 227000,
        left: { emitted_steps: -9007199254740991, radius_um: 45000, steps_per_revolution: 3200 },
        right: { emitted_steps: 9007199254740990, radius_um: 46000, steps_per_revolution: 1600 } };
    live(r, f);
    const v = r.view(1), d = describeObservations(v);
    assert.equal(d.accelValues, "X -0.500 · Y 1.250 · Z 1.000");
    assert.equal(d.gyroValues, "X 1.500 · Y -2.500 · Z 0.000");
    assert.equal(d.wheelLeft, "-9007199254740991 STEP · r 45 mm · 3200 STEP/rev");
    assert.equal(d.wheelRight, "9007199254740990 STEP · r 46 mm · 1600 STEP/rev");
    assert.equal(d.wheelTrack, "227 mm");
    for (const status of ["stale", "out_of_sequence", "unavailable"] as const) {
        const unreadable = describeObservations({ ...v, acquisition: status, wheels: status });
        assert.equal(unreadable.accelValues, "—"); assert.equal(unreadable.gyroValues, "—");
        assert.equal(unreadable.wheelLeft, "—"); assert.equal(unreadable.wheelRight, "—");
        assert.equal(unreadable.wheelTrack, "—");
    }
    const changed = describeObservations({ ...v, wheels: "geometry_changed" });
    assert.equal(changed.wheelTrack, "—");
    assert.equal(changed.accelValues, d.accelValues);
    const historical = describeObservations({ ...v, connected: false, live: false });
    assert.equal(historical.wheels, "Historical");
    assert.equal(historical.wheelLeft, d.wheelLeft);
    assert.equal(historical.accelValues, d.accelValues);
});

test("v2 full motion state survives retention and rejects wrong versions", () => {
    const f = frame();
    f.operation = {state:"armed",stop_reason:null};
    f.wheels = {sample_time_us:f.attitude.sample_time_us!,left:{emitted_steps:0,radius_um:50000,steps_per_revolution:3200},
        right:{emitted_steps:0,radius_um:50000,steps_per_revolution:3200},track_width_um:250000};
    f.time_us = f.attitude.sample_time_us!;
    f.sequence=0;
    const m = {status:"baseline", segment_id:0,max_steps_per_s:{left:15000,right:15000},
        origin_wheel_us:f.time_us,origin_attitude_us:f.time_us};
    const packet=()=>JSON.stringify({transport_version:2,clock_id:"h1",published_us:0,state:{...f,version:2,motion:m}});
    assert.deepEqual(JSON.parse(JSON.stringify(decodeTimed(packet(),2).motion)),m);
    assert.throws(()=>decodeTimed(packet(),1));
    const r=new Receiver(2);
    r.open(0);
    r.clock.observe({clock_id:"h1",host_time_us:0},0,0);
    assert(r.receive(packet(),0));
    advance(f,7001);
    assert(r.receive(packet(),1));
    assert.deepEqual(JSON.parse(JSON.stringify(r.view(1).motion)),m);
    advance(f,93000);
    assert.throws(()=>decodeTimed(packet(),2));
    assert.throws(()=>decodeTimed(packet().replace('"status":"baseline"','"status":"invented"'),2));
});

test("v2 rate-window chronology and metric graduations", () => {
    const f=frame();
    f.operation={state:"armed",stop_reason:null};
    const t=f.attitude.sample_time_us!;
    f.time_us=t;
    f.wheels={sample_time_us:t,left:{emitted_steps:0,radius_um:50000,steps_per_revolution:3200},
        right:{emitted_steps:0,radius_um:50000,steps_per_revolution:3200},track_width_um:250000};
    const m={status:"conditional",segment_id:0,max_steps_per_s:{left:15000,right:15000},
        origin_wheel_us:t-30000,origin_attitude_us:t-30000,previous_wheel_us:t-2400,previous_attitude_us:t-2400,
        sample_wheel_us:t,sample_attitude_us:t,rate_start_wheel_us:t-16800,rate_start_attitude_us:t-16800,
        left_arc_um:0,right_arc_um:0,forward_um_s:1234,wheel_yaw_mdeg_s:4321,gyro_up_mdeg_s:1122,
        x_um:123,y_um:-456,relative_heading_mdeg:321,provenance:"conditional_step_attitude",uncertainty:"unbounded"};
    const packet=(motion:unknown)=>JSON.stringify({transport_version:2,clock_id:"h1",published_us:0,state:{...f,version:2,motion}});
    assert.equal(decodeTimed(packet(m),2).motion?.status,"conditional");
    for(const bad of [{...m,rate_start_attitude_us:t-18001},
        {...m,rate_start_wheel_us:t-2000,rate_start_attitude_us:t-2000},
        {...m,rate_start_wheel_us:t-16000,rate_start_attitude_us:t-16000},
        {...m,rate_start_attitude_us:undefined}]) assert.throws(()=>decodeTimed(packet(bad),2));
    for (const [minimum,want] of [[.013,.02],[.021,.05],[.101,.2],[.6,1],[1.01,2],[6,10]]) {
        assert(Math.abs(metricStep(minimum)-want)<1e-12);
    }
});

test("pilot proportional axis, dead zone and opposing keyboard keys", () => {
    assert.equal(axis(.05),0);
    assert.equal(axis(-.1),0);
    assert.equal(axis(2),1);
    assert.equal(axis(-2),-1);
    assert.ok(Math.abs(axis(.55)-.5)<1e-12);
    assert.equal(keyAxis(new Set(["ArrowUp"])),1);
    assert.equal(keyAxis(new Set(["ArrowDown"])),-1);
    assert.equal(keyAxis(new Set(["ArrowUp","ArrowDown"])),0);
    assert.equal(keyAxis(new Set(["ArrowLeft","ArrowRight"])),0);
});

test("pilot grace is bounded and cannot mask a fault, disconnect or pause", () => {
    const f = frame();
    const r = fresh();
    live(r, f);
    const base = r.view(1);
    assert.equal(base.frame?.attitude.state, "valid");
    for (const status of ["transport_delayed","transport_stale","clock_unavailable","source_frozen"] as const) {
        const view = {...base,status,live:false};
        assert(retainGesture(view, 400));
        assert(!retainGesture(view, 400.001));
        assert(!retainGesture({...view,connected:false},100));
        assert(!retainGesture({...view,error:"bad"},100));
        assert(!retainGesture({...view,frame:{...f,run_state:"paused"}},100));
        assert(!retainGesture({...view,frame:{...f,attitude:{...f.attitude,state:"invalid"}}},100));
    }
    for (const status of ["inhibited","invalid","stale","degraded","awaiting_progress","data_error","ended"] as const)
        assert(!retainGesture({...base,status},100));
});
