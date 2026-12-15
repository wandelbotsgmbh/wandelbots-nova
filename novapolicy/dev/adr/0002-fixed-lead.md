# 0002 A fixed lead

Status: accepted, 2026-11-18. The loud stop it also decided (the late-acknowledgement guard) was
removed on 2026-11-23 with the other diagnostics; the fixed lead stands.

**Context.** A waypoint must reach the controller about 67 ms before it is due, plus the
network round trip (`SINGLE_STEP_MARGIN_MS`: 33 ms ahead was rough on a virtual UR10e, 67 ms
smooth). Over a VPN the round trip ranged from 40 to 220 ms.

**Decision.** Waypoints are due `ActionChunkConfig.max_expected_latency_ms` (default 100 ms) after
their reference, as MoveIt Servo's `max_expected_latency`. The measured round trip is only a
guard: five one-step waypoints in a row that arrive with less than 67 ms left stop the run with
`MotionError` ("over budget"). (Removed 2026-11-23: nothing reads the round trip any more.)

**Alternative measured.** A lead adapted to the measured round trip: when the latency rose, the
motion degraded without a word, which proven systems (MoveIt Servo, UMI, Diffusion Policy,
robot streaming interfaces) avoid the same way.

**Consequences.** The arm follows the policy one lead late; closed-loop policies are trained
with that delay. 100 ms fits a policy running on the NOVA instance (93 ms left on arrival). Over
a VPN 250 ms was needed at first; with the playback clock (ADR 0017), 150 ms is enough (RL reach,
2026-11-24: path max 19 mm and lag 95 mm at 100 ms, 9 mm and 41 mm at 150 ms, no better at 200 ms).

**Update 2026-11-26.** Without the guard a late link went unnoticed: CI's one-step integration
test (30 ms of inference, GitHub runner to a cloud instance) had every target reach NOVA after
it was due. NOVA skipped them all, the arm overshot once and stood still (16-17 deg rms against
the commanded path). Reproduced on a virtual UR10e by delaying each request 60 ms on its way out.
The session now times each request against NOVA's acknowledgement (`ACTION_CHUNK_RECEIVED`, one
per request) and warns once when a caller step was already due at it, counting them at the
stop. A warning, not a stop, like the warning for steps already due at the send.

**Update 2026-12-07.** The warning wasn't enough: CI's one-step integration test failed whenever
the GitHub runner was in Azure westus or westus2 (7 of 7 runs; 22 of 22 passed from other
regions). Reproduced locally with a proxy that delays both directions: at about 120 ms of round
trip the targets reached NOVA after they were due, and at 160 ms the arm stood still (15 deg
rms). The lead of 200 ms covers the round trip, the 30 ms of inference and the controller's
margin only up to about 100 ms of round trip, and the floor that should keep one-step targets
plannable (`now + SINGLE_STEP_MARGIN_MS`) was measured on a clock that lags the server by one
way, before the waypoint travels the other way.

One-step targets are now due no earlier than `now + round trip + SINGLE_STEP_MARGIN_MS`. The
round trip is the smallest request-to-acknowledgement time of the last 30 requests (`RoundTrip`);
the answer to the initialize request gives the first sample, so the first targets are not dated
too early. When the floor wins, the target goes one step above it, so jitter in "now" nudges the
playback clock (ADR 0017) instead of resetting it at every sample. This floor is not the adaptive
lead rejected above: the configured lead still applies whenever it is long enough, and when the
floor wins the session warns once and counts those targets at the stop. A link slower than
configured now delays the arm, with a warning, instead of stopping it.

Measured on a virtual UR10e against the commanded path, with 40 ms of round trip before the
proxy: 15 deg rms before, at +120 ms; after, 0.11 to 0.33 deg rms at +120 ms (three runs),
0.17 at +160 ms and 0.18 at +200 ms. Multi-step chunks are unchanged: `DropLate` and NOVA skip
their late steps and the rest of each chunk runs. At +200 ms the two continuous multi-step tests
of `test_pipeline_live.py` exceeded their 2 deg peak (2.8 deg; 0.26 deg rms).
