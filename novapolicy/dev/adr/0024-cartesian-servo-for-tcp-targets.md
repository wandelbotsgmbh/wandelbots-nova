# 0024 TCP targets can be followed in joint space, within every speed limit (opt-in)

Status: proposed, 2026-12-01. `CartesianServo` and `CartesianServoCore` in
`pipeline/modules/cartesian_servo.py`, kinematics in `mapping/kinematics.py`. Builds on ADRs 0022 and
0023. Meant to move into NOVA's waypoint follower (wb-planner) later: the core uses numpy, the
DH parameters and the limits only.

**Context.** With the TCP limit lowered on the controller, teleoperation through `SpringServo`
(TCP waypoints) paused after about 3 s with `Jogging paused: singularity (Elbow linear velocity
432 exceeds limit 400)`, at a Jacobian condition number of 8. Measured on a virtual UR10e:

- The client limits the TCP only; it cannot see the joints or the elbow.
- NOVA's follower, `(waypoint - q) / time left` without feedforward, overshoots a path within the
  limits once it uses more than about half its acceleration cap (`v_max / 0.14 s`): joint 0
  zigzagging at 1.5 rad/s with the path at 50% / 67% / 80% of the cap, measured speed +1% / +26% /
  +37%.
- The description reports an elbow limit of 1500 mm/s while NOVA pauses at the TCP's value (UR
  limits TCP and elbow with one value, SF6 "Speed Limit TCP & Elbow").
- Everything the client needs is available without a call in the loop: the description (DH
  parameters, limits, TCP offsets, mounting) once at start, the joints and TCP pose on the state
  stream. NOVA's IK endpoint is not: 73 ms per call from a client 45 ms away.

The research (ADR 0023 prior art) gives the method: scale the whole motion by one factor so the
path is kept, never let the reference run ahead, enforce point speeds where the kinematics are.

**Decision.** `CartesianServo` takes live TCP targets (`jog_tcp(...).set_target(pose)`; with it
in the pipeline the TCP jogger's session sends joint waypoints) and sends joint waypoints over 400 ms, on the controller's own cycle (the description's
`cycle_time`: UR 8 ms, KUKA 4, Yaskawa 16, FANUC 24-44) and about 32 ms apart, integrating in steps
of the cycle divided to at most 8 ms. Each step of `CartesianServoCore`:

1. The reference is a critically damped spring on the TCP pose, as UR's servoj,
   `a = gain (e - lookahead v_ref)`, its acceleration scaled as a whole to the TCP's and, mapped to
   the joints (`J^# a`), to `task_acceleration_share` (0.5) of each joint's: task scaling at
   acceleration level (Flacco, De Luca & Khatib, ICRA 2012, eq. 22; they also subtract `J' q'`,
   omitted here).
2. `q' = J^# (f v + K e_ref)`: the reference's velocity fed forward plus a fixed gain on the
   commanded TCP's distance from it (resolved-rate control, Lynch & Park, Modern Robotics,
   eq. 11.16). `J^#` is the damped least squares inverse with Maciejewski & Klein's (1988)
   damping.
3. `f`, the factor closest to 1 for which every joint stays in its box (its speed limit and
   `sqrt(2 a d)` before its position limit, Flacco et al. eqs. 10-12) and every point of the arm
   (each joint's origin, the flange, the TCP) within one linear speed limit, the exact interval
   of `|f J u + J w| <= v`; the TCP's rotation within its own. Lowered toward a singularity by MoveIt Servo's factor (condition number 17 to
   30, `velocityScalingFactorForSingularity`).
4. The limited velocity becomes the reference's state, `v_ref = f v`, as servoj and Ruckig keep
   their commanded state: nothing winds up.

A new target takes effect at its due time: until then the module advances on the previous
target, which is the path NOVA already has queued. Re-simulating that stretch with the new target
started every chunk off the queued path, and NOVA's follower jumped to it (measured below).

Limits, from the controller's own description: joint speeds at 0.85; joint accelerations
`min(reported, v_max / 0.14 s)` at 0.5; one linear limit for every point, 0.85 times the lowest of
the TCP's, elbow's and flange's. Along a straight rigid link speed peaks at its ends, so the
points cover the arm without knowing which point a vendor calls the elbow: on a rigid link
velocity is affine in position, so its norm is largest at the link's ends, which covers the
chain between DH frames; casings and joint centres off the DH chain, and a long tool, are not
covered. At start the kinematics are built for the TCP the state stream reports and
checked against it: forward kinematics of the streamed joints must give the streamed TCP pose
within 1 mm and 1 mrad, relative to the mount or with the mounting applied; otherwise the session
refuses to start.

Mine rather than published, checked 2026-12-01: the combination; the box's acceleration term
`q'_prev ± a dt` (Flacco et al. derive it, then do not use it); `sqrt(2 a d)` applied to the
distance to the target (ArduPilot's `sqrt_controller` does the same); widening the acceleration
box when nothing fits (to the follower's full cap, then dropped; speeds and positions never),
and then scaling the whole command, correction included, until the speeds fit (as SNS and
MoveIt scale the whole command); leaving a singularity not slowed (MoveIt slows it on a wider ramp and halts past 30;
with the factor on the reference's own speed that kept the arm there); the one-limit-for-every-point
rule; targets taking effect at their due time; the margins (measured, not derived).

**Coverage.** Forward kinematics from NOVA's DH parameters match NOVA's own forward-kinematics
endpoint for all 156 arm and positioner models in its catalog (152 six-axis arms of ABB, FANUC,
KUKA, Staubli, Techman, UR and Yaskawa, plus 1- and 2-axis positioners; within 1e-3 mm and
1e-6 rad at 20 random configurations each). The 3 linear tracks (one prismatic joint) are
refused.

**Vendors driven** (virtual robots, the Quest script, 200 ms lead; tracking = the measured TCP
against the path sent, after the follower's lag):

| robot | cycle | finished | tracking rms / p99 | reversals measured vs sent |
| --- | --- | --- | --- | --- |
| UR10e, UR5e, UR10e mounted (300, -200, 100 mm, 1.2 rad) | 8 ms | yes | 0.91 / 5.3 mm (UR10e) | 12 vs 2 |
| ABB IRB 1200, Staubli TX2-60, Techman TM12S | - | yes | jitter 0.28-0.97 mm | - |
| Yaskawa GP7 | 16 ms | yes | 0.67-1.36 / 3.1-7.6 mm | 6-9 vs 4-6 |
| FANUC ARC Mate 100iD | 24 ms | yes | 0.52 / 3.0 mm | 7 vs 6 |
| FANUC CRX-10iA | 44 ms | yes | 0.53-0.68 / 2.6-2.8 mm | 9 vs 9 |
| KUKA KR16 R2010-2 | 4 ms | yes, but oscillating | 370 mm | 91 vs 3 |

With waypoints on a fixed 8 ms grid the controllers with other cycles tracked badly: Yaskawa
11.3 mm rms with 48 reversals against 6 sent, FANUC 4.6 mm, the CRX 38.9 mm with 197 reversals.
The KUKA oscillates by about +-0.5 rad on A2 even on a raw, slow joint ramp without any module
(0.1 rad/s, `pipeline=None`): NOVA's virtual KUKA, not the client. Mounting is handled by the
start check. A tool offset could not be tested: after adding a TCP or a mounting the virtual
controller rejected its motion group for over 90 s when addressed as `0@`, fine with the id the
controller reports.

**Simulated** (unit tests, UR10e kinematics): straight 600 mm moves faster than the arm can go,
with joint speed, acceleration, a singularity and a 400 mm/s point limit binding in turn: the TCP
leaves the line by at most 0.18 mm, overshoots by at most 0.33 mm, stops within 0.1 mm; no limit
exceeded. Turns at the angular limit pass the target by about 1 mrad. A target out of reach in
three directions stops the arm at condition number 38-43; it comes back with the target in
1.4-2.0 s.

**Measured** on a virtual UR10e, the Quest mock's full script (13 s, hand up to 2 m/s), client
over a network with 45 ms round trip, two runs per row:

| | TCP/point limit | lead | finished | commanded elbow p99 | measured elbow max | follower at accel cap |
| --- | --- | --- | --- | --- | --- | --- |
| `SpringServo` | 400 | 100 ms | no, paused at ~3 s | - | 400 (paused at 432) | - |
| first joint servo | 400 | 100 ms | yes | 339 | 351-554 | 6-14% |
| + targets at their due time | 400 | 100 ms | yes | 325-339 | 344-514 | 0.4-2.3% |
| + 200 ms lead | 400 | 200 ms | yes | 330-337 | 340 | 0.4-1.1% |
| final, default limits | 1500 | 100 ms | yes | - | 467-497 (limit 1275) | 1.1-1.6% |

The remaining spikes at a 100 ms lead (514 mm/s in one run) were chunks reaching NOVA after they
were due, 1.5-2% of steps over this network: NOVA kept the older forecast and then jumped. With a
200 ms lead there were none, at 100 ms more lag. A real UR stops at the limit plus 50 mm/s.

At the default limits, against `SpringServo` (two runs each): joints at 0.64 of their limits
instead of 1.00 (saturating), TCP jitter (distance from its own 64 ms moving average) 0.62-0.64 mm
rms instead of 1.36-1.46 mm, tracking error 21-23 mm rms instead of 32-35 mm, at about half the
speed (TCP p99 436 instead of about 890 mm/s). A reference using twice the acceleration share was
30% faster but sat at the follower's cap four times as often, with more jitter; the share stays
0.5. In one run of eight early on the arm stopped after 1.8 s while the loop went on, no error
reaching the client; it did not recur in about twenty later runs; the cause is not known.

**Faster** (2026-12-02, a k8srun instance 13 ms away, 200 ms lead, the Quest script at 1.5 and 2
times its speed, the hand up to about 4 m/s; one run each):

| | joints, share of limit | fastest point (limit) | tracking rms / p99 | reversals measured vs sent |
| --- | --- | --- | --- | --- |
| `CartesianServo`, UR10e 1.5x | 0.53 | 565 (1500) | 0.60 / 2.2 mm | 8 vs 5 |
| `CartesianServo`, UR10e 2x | 0.43 | 520 (1500) | 0.46 / 3.1 mm | 6 vs 4 |
| `CartesianServo`, UR10e at 400 mm/s, 2x | 0.44 | 356 (400) | 0.34 / 1.3 mm | 4 vs 2 |
| `CartesianServo`, FANUC CRX-10iA 2x | 0.42 | 457 (1000) | 0.63 / 2.2 mm | 10 vs 7 |
| `CartesianServo`, Yaskawa GP7 2x | 0.43 | 629 (1500) | 2.36 / 11.0 mm | 18 vs 4 |
| same, `acceleration_fraction=0.35` | - | 480 | 0.93 / 3.1 mm | 7 vs 3 |
| same, `acceleration_fraction=0.25` | - | 354 | 0.42 / 2.3 mm | 4 vs 4 |
| `SpringServo`, UR10e 2x | 1.00 | 799 (1500) | 68.6 / 198 mm | 4 vs 5 |
| `SpringServo`, UR10e at 400 mm/s, 2x | 1.00 | 533 (400) | 21.2 / 77 mm | 5 vs 10 |
| `SpringServo`, Yaskawa GP7 2x | 0.57 | 850 (1500) | 0.73 / 3.5 mm | 7 vs 7 |

Tracking is the measured TCP against the path sent, after the follower's lag. `SpringServo`
saturates the UR's joints and falls up to 198 mm behind its own path; at 400 mm/s a point of the
arm ran at 533 mm/s. The Yaskawa's follower overshot when the path braked near its acceleration
cap (`3.84 / 0.14 = 27.4 rad/s²` on joint 3), which the widened box allows: a lower
`acceleration_fraction` fixes it at a cost in speed. It is not the cycle alone (the CRX, 44 ms,
tracked at 0.5); the default stays 0.5 and a robot that rings needs a lower one.

**Review** (literature and source, 2026-12-01): no simpler proven method meets both hard
constraints (keep the path, limit the speed of points on the arm). For a six-axis arm, SNS task
scaling and Dahl & Nielsen's online time scaling reduce to the one-dimensional interval computed
here; a QP (mink, daqp: about 10 us per solve) would give the same solution with an exact
polytope. Taking a target at its due time and never rewriting the committed prefix matches
MoveIt Servo's rolling window, ROS JTC trajectory replacement, Apollo's trajectory stitching and
Real-Time Chunking (Black et al. 2025). Taken from the review: the exact interval for point
speeds (the triangle inequality falsely reported no fit) and the fallback scaling the whole
command (it clipped joints, which broke the point limits and let the reference wind up).

Open from the review, not done: re-anchoring to the measured joints after a pause or stale
targets (the module uses them only at start; a candidate for the one silent stop);
discrete-time feasible position bounds (Del Prete, RA-L 2018) instead of widening the box; the
`J' q'` term in the reference's acceleration (at 1.5 rad/s it is about half the budget); a
per-link `|omega| r` margin for casings and tools; the FANUC coupled J2/J3 limit
(`coupled_shoulder_elbow_joint`, a linear row on `q'`); the condition-number thresholds 17 and
30 depend on the arm's size in metres.

**Not tested.** A TCP offset on a robot, a FANUC's coupled J2/J3 limit, running on the
instance.

**Consequences.** Opt-in. With it, `jog_tcp` sends joint waypoints and refuses `set_chunk`;
`jog_joints` refuses it. Over a network the lead must exceed the
worst round trip by enough that no chunk arrives late (`ActionChunkConfig.max_expected_latency_ms`);
run the client next to NOVA. The 0.5 acceleration share costs speed until NOVA's follower tracks
with feedforward.
