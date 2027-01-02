# GUI-03 — Transport freshness amendment (candidate)

Accepted scope: Lionel closed GUI-02-R1 at
`37fe57baa1706bfb4f8f046b24c443c3a085f5d6` and authorized GUI-03,
including the transport freshness requirements discussed after GUI-02.
This amendment is submitted with GUI-03 for independent qualification;
it is not a retrospective change to the GUI-02 verdict. The frozen
[GUI-01-R1 design](gui-design.md) and [state v1 schema](gui-state-v1.schema.json)
remain byte-identical. Only the explicit rules below supplement or supersede
their browser transport, reconnect and validity rules. All other rules,
including the 7,000 µs source-age gate and display fault precedence, remain.

## 1. Reference window and throughput

| Item | Requirement |
| --- | --- |
| Source publication | nominal 60 Hz (16.67 ms), unchanged |
| Reference useful link throughput | 100,000 bytes/s (0.8 Mbit/s), bidirectional responsive link; not a hard throughput admission gate |
| Host-to-browser transition dispatch | existing 50 ms target on responsive local reference host |
| Host publication-to-display age upper bound | at most 100 ms at each validity calculation authorizing live Valid or GyroOnly attitude |
| Source sample age | at most 7,000 µs, unchanged |
| Source progress and valid-envelope liveness | strictly more than 500 ms causes frozen/stale respectively, unchanged |

100 kB/s is a reference test point for nominal state sizes, not a guarantee
for every structurally legal 16 KiB message or arbitrary transport overhead.
Measure state and timed-envelope byte counts, link throughput, delay and
closure on nominal and richer optional blocks. Characterize 5, 25, 40,
50, 75, 100 and 200 kB/s separately; report responsive reference performance
at 100/200, and require no live pose if the display delay gate is violated at
any throughput. Transition bursts, operating-system buffering and the
observer's actual scheduling matter; do not fix TCP's sliding window or
silently lower the source frequency. The existing bounded queue, Ping/Pong,
ordered critical transitions and client isolation remain unchanged. The
renderer is not a transport safety supervisor.

## 2. Additive transport timing, no change to state v1

The existing same-origin read-only WebSocket endpoint `/api/v1/state`
continues to send the exact v1 state object to legacy observers. GUI-03
must request and confirm WebSocket subprotocol `adele-timed-v1`; it shall
not fall back to an untimed stream and assert live validity.

Under that subprotocol each text message is precisely the following envelope
(with no additional properties), containing the unchanged complete v1 object:

```json
{"transport_version":1,"clock_id":"h_example","published_us":1000000,"state":{}}
```

The empty state above is illustrative only; actual `state` must satisfy
the frozen v1 schema. The envelope limit is 16 KiB + 512 bytes, and the
contained state remains limited to 16 KiB in UTF-8. Both must pass the
strict lexical gate. `clock_id` is an opaque 1..128-character ASCII
alphanumeric/underscore/hyphen identifier for one host monotonic clock.
`published_us` is a nonnegative safe integer timestamp in that clock,
floored to microseconds. The host samples it at entry to serialized
publication before validation, not at WebSocket send, receipt or render.
A reconnection receives the current cached publication with its **original**
stamp; a terminal heartbeat gets a new host stamp but identical source
time/state. Do not advance the producer's sequence for host heartbeats.
The browser rejects clock identity changes or regressions on one connection.
Reset source state only according to actual stream epochs; host time is not
source time. Legacy clients remain supported but are not GUI-03-qualified.

A same-origin read-only HTTP GET `/api/v1/clock` returns exactly
`{"clock_id":"h_example","host_time_us":1000000}` from the same clock, with
no-store caching. The endpoint enforces the existing exact Host and, when
present, exact Origin rules. This clock has no physical or controller data.
No application message or command is introduced on the WebSocket.

## 3. Unsynchronized clocks and conservative display age

Use local browser monotonic `performance.now()` (ms). A clock request
sent at t0 and received/decoded at t1 brackets the host timestamp H (ms)
within that interval, because the host samples H between request departure
and response reception. No clock offset or symmetric transit delay is
assumed. Given the frame stamp P in ms, at local render time t the
conservative upper age is:

```text
U = H + (t - t0) + 0.001 * (t - t0) + 1 ms - P
```

The last terms cover an explicit assumed relative clock rate tolerance
of 0.1% and 1 ms timestamp quantization/scheduling precision. Use the
latest successful bracket for the same clock identity, refresh every
1 s, reject samples with RTT >1 s, and expire the bracket >2.5 s after t1.
An absent, mismatched, expired, regressing or inconsistent bracket
(e.g. negative computed upper age) cannot assert live attitude; do
not clamp a future stamp to fresh. Recompute U at every display refresh,
not just at envelope receipt. At 100 ms inclusive the delay gate passes;
above 100 ms it fails even while valid frames and source progress continue.
This bound applies at the instant of the validity calculation, not
continuously to pixels retained until the next render. Independent GUI-03
qualification observed up to 128 ms of visible age; throttling or
suspension may extend it further. GUI-05 owns rendering qualification.
The 100 ms calculation threshold is unchanged.
This is a conservative software estimate under the clock-rate and
monotonicity assumptions; verify these in the reference environment.
Background suspension invalidates the bracket; on return reconnect and
require fresh evidence. Browser scheduling, device sleep, and unobservable
upstream latency before trusted host receipt constrain the claim: the
bound is host-publication-to-display, not absolute IMU-to-photon latency.
Non-wall-paced replay/real source clocks never enter U.

## 4. Reconnect and status precedence (R1-O1 / R1-O2)

Supersedes only the conflicting reconnect wording in GUI-01 §5: the
host sends its current committed cached state immediately under the
publication lock, with its original host stamp, before later transitions.
The receiver treats the first running frame in **every** epoch as awaiting
progress; a subsequent accepted frame must strictly advance source time
before Valid or GyroOnly can be displayed live. Duplicate times, host
heartbeats and transport sequence changes do not satisfy this. A reconnect
clears the previous epoch display and sample/geometry/progress baselines,
while known faults and terminal state in the newly received snapshot are
visible immediately. Legitimate pause/resume does not create live
validity without actual clock advance.

Retain the original §4 priority table through row 10, including inhibition,
faults and terminal reasons. Insert the following before original rows 11/12:

| Condition on otherwise source-fresh running attitude | Primary status; pose |
| --- | --- |
| No strict source progress yet in this epoch/resume | awaiting_progress; historical only |
| No usable host clock bracket | clock_unavailable; historical only |
| U > 100 ms | transport_delayed; historical only |

The upper delay is also displayed independently when available; higher
priority statuses never erase known fault/stop/end reasons. Freeze,
disconnect and malformed frame timers retain their original semantics.
Optional acquisition/wheels remain independently checked, never a
substitute for the attitude. Report each raw accelerometer and gyro
measurement status separately (available, missing, saturated, invalid).
Label retained optional observations historical when disconnected, delayed,
source-frozen, paused, ended, rejected, or awaiting source progress/clock
evidence. Optional chronology/geometry failures are unusable independently
of attitude validity. Show sample time and age at capture in source time,
not an inferred current sample age. A fresh optional observation may coexist
with invalid or inhibited attitude.

For a closed socket or an open socket without a valid envelope for more
than 500 ms, schedule a single reconnect after 1.5 s, cancel it when
transport recovers, and recheck the condition before connecting. Pause
automatic retries while hidden, reconnect on visibility return; source
freeze or estimator faults alone do not trigger a retry.

The GUI cannot prove freshness upstream
of the host or motor safety, and offers no control.

## 5. Acceptance

- Prove timed vs untimed state parity (including late raw clock regression,
  faults and terminal heartbeat), original timestamp retention across
  reconnect and queueing, and exact host clock identity/ordering.
- Challenge lexical, schema, semantic, epoch and optional guards with
  independent cases, including exact 7,000/7,001 µs, 500/501 ms, and
  100 ms / strictly greater than 100 ms cutoffs.
- Real browser: nominal F1/F6/real-shaped source, delayed delivery while
  source progresses, reconnect during source failure, visibility resume,
  loss/recovery, clock delay/asymmetry/expiry, terminal/fault visibility.
  Test actual supported desktop browser in Lionel's environment and record
  measurements; GUI-05 owns rendering FPS qualification.
- Verify transport controls and GUI-02 regressions, ordinary build/tests,
  and integrity of simulator, embedded crates, frozen schemas/contracts
  and prior SIM-00 executable inputs before reusing prior campaign proofs.
  Qualification/mutations and throughput campaigns stay out of automatic CI.
