# SIM-06 — Observation timing and production-control boundary

The adapter uses the existing EstimatedBalanceController and InertialSample.
No plant truth or calibration inferred from plant parameters is accepted by
the adapter. A quantized triad with an invalid axis is Invalid, otherwise a
saturated axis makes it Saturated; only valid triads are Available. The
timestamp is floor(acquisition_ns/1000). AccelerationAid is always Absent.
Caller calibration, mounting, timing, PID gains and synthetic authorization
remain explicit. No physical qualification is asserted.

## Independent clocks (O-5)

ClockedSensor is the sensor interface for scheduled simulation. It separates
physical-time interpolation knots from the rational stochastic calendar
(origin + floor(n*1e9/noise_hz)). The caller must split at every noise tick.
At a tick the prior stochastic values drive the filter up to that tick,
then white noise is renewed and Brownian drift increments with sqrt(delta_t)
on the right. Extra solver/event boundaries advance deterministic drift and
the filter without drawing randomness. Noise is zero-order held between
ticks, with no anticipatory interpolation of a future draw. Choose and record
noise_hz explicitly (416 Hz is a useful nominal synthetic choice). Physical
forcing approximation still depends on knot refinement; filtered output
need not be bit identical across different physical knot schedules.
The original Sensor::advance_to remains available for explicitly sampled
SIM-05 experiments.

The seed derivation now mixes the root before adding stream-domain offsets,
removing the specific adjacent-axis alias identified in m-13. This changes
the seeded trajectories relative to SIM-05; replay is within the same
algorithm version and target. It is not a mathematical guarantee against
all cross-seed collisions. The 12 stream identifiers and generator remain
documented and tested.

## Event calendar and production calls

Schedule provides exact rational acquisition times and independent,
counter-based nonnegative delivery jitter. Missing acquisitions consume
their calendar slot; they do not produce a sample or renew watchdog anchors.
Adapter queues observations by delivery/acquisition and serializes actual
production calls. Simulated entry/projection/completion times are passed as
the clock callback is invoked. Early production returns finish at their
last clock reading. The external gate tracks the last accepted anchor and
gyro-only episode independently; stale expiry is strict, gyro-only expiry
inclusive. A busy call may have already advanced the private production
clock: its result and snapshot are suppressed until its virtual finish;
inhibition is immediate and deferred production watchdog/disarm uses the
completion clock, never an earlier one. Accepted output is only applied
after transport. SIM-06-R1 uses a bounded transport queue rather than a
single overwrite slot. Commands mature in (delivery timestamp, acquisition
timestamp) order, including equal-time completion/transport; an older command
that arrives after a newer applied command is explicitly suppressed. A command
whose acquisition age exceeds the configured watchdog age at transport
completion latches Watchdog instead of applying stale demand. SIM-06-R2 also
schedules the expiry of the currently applied command independently of the
latest successful calculation, using its acquisition timestamp (floor to
microseconds) and the existing inclusive maximum age. At the first invalid
microsecond the adapter latches Watchdog, clears demand and all in-flight
transport, before processing equal-time arrivals or completions. A newly
applied command renews only the applied-command anchor; calculation alone
does not renew it. This is a simulator-side output safety gate, not a change
to the embedded controller or proof of a physical motor cutoff. Queue exhaustion
latches QueueBudget. All transport is canceled on inhibition, production
fault, disarm or reset. Explicit reset is refused while the production
callback is in flight.
No asynchronous preemption or measured WCET is claimed.

The caller is responsible for advancing physics to each event boundary,
applying previous inputs and physical termination first, and delivering the
right-continuous sensor state. The scripted SIM-04 scheduler remains a
timing fixture. Actual gain search, full plant closed-loop scenarios, and
C2/C3 acceptance are SIM-07, not part of this adapter.

The observation_pipeline coordinator supplies the minimum of the noise,
acquisition and adapter calendars to the physical driver. It advances the
clocked sensor on left-limit forcing, applies the right-limit truth at
discontinuities, and enqueues the observation before equal-time deliveries.
It returns the actual acquisition for diagnostics, except for explicit
missing acquisitions. Production adapter lifecycle and prior physical
termination remain explicit. SIM-07 owns the full mechanical feedback loop.

When coordinating with Pipeline, use Adapter::inhibit() at the current
shared boundary, then Pipeline::advance_to for the next boundary (including
equal-time events). Adapter::inhibit_at advances the adapter alone and is
intended for standalone adapter tests or terminal use without further
Pipeline advancement; it must not be used to advance a live Pipeline's
adapter independently. Advance the physical/sensor timeline to the
termination boundary with inhibition already asserted, never publish a
command at that boundary after termination.
