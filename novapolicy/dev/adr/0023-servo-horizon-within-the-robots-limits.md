# 0023 SpringServo stays within the robot's speed and acceleration limits

Status: proposed, 2026-12-01. `SpringServo` in `pipeline/modules/spring_servo.py`, the limits
in `mapping/motion_limits.py`. Builds on ADR 0022.

**Context.** Teleoperating with a Meta Quest controller faster than the arm can go made the arm
shake. `SpringServo` ran its spring with fixed limits (1500 mm/s, 8 m/s² for the TCP; 3 rad/s,
40 rad/s² for rotation or each joint), whatever the robot could do. When the arm could not follow
the path, NOVA's follower chased waypoints whose time was nearly up with
`(waypoint − q) / time left` at its acceleration caps, and the arm overshot and rang when the hand
stopped. A spring that brakes harder than the arm can is enough for that, even without a speed
mismatch.

**Decision.** At start the session reads `operation_limits` from the motion group description:
`manual_limits` while the controller is in a manual mode, `auto_limits` otherwise (and the other
set when one is missing). Any module with `uses_motion_limits = True` gets them as
`ModuleContext.motion_limits`. `SpringServo` caps each of its speeds and accelerations at
`robot_limit_fraction` (0.85) of the robot's: TCP velocity, acceleration, orientation velocity
and acceleration in TCP mode, each joint's velocity and acceleration in joint mode. The fraction
leaves the follower room to correct errors; a path at exactly the limit leaves none. A failure to
read them logs a warning and keeps the settings, as for `JointClamp` (ADR 0015).

**Simulated** (1-D TCP, a follower with NOVA's law `v = (waypoint − q) / time left`, velocity
cap `v`, acceleration cap `v / 0.14 s`; a 300 mm flick at up to 2.2 m/s and a ±60 mm zigzag;
script in the session scratchpad, not in git):

| arm limit | spring | flick overshoot | velocity reversals |
| --- | --- | --- | --- |
| 500 mm/s | defaults | 28 mm | 11 |
| 500 mm/s | capped at 0.85 × the arm | 0 mm | 4 |
| 1000 mm/s | defaults | 31 mm | 9 |
| 1000 mm/s | capped at 0.85 × the arm | 0 mm | 5 |

**Rejected: a leash to the measured arm.** Pulling the spring back when the measured arm trailed
the path by more than 30 mm cut the flick overshoot only where the arm was much slower than the
spring (28 to 17 mm at 500 mm/s, none at 1000 mm/s), and none of the systems checked does it
(below). Setting the spring's speed to the arm's measured speed when pulled made it worse
(40 mm).

**Prior art** (source read 2026-12-01). Limits taken from the robot's own configuration are
standard: UR `servoj` runs this same spring on the controller, on the commanded joint state,
capped by the joint config's limits with one scale for all joints; MoveIt Servo scales all
joints by one factor so the Cartesian direction is kept. None of the systems checked (MoveIt
Servo, ros2_control JTC, Ruckig, libfranka, UR client library, KUKA RSI/FRI, UMI, LeRobot,
GELLO, Deoxys) re-seeds its reference from the measured state on a tracking-error threshold:
they integrate from the commanded state (Ruckig's author warns that measured feedback makes
noise replan the whole trajectory) and use the measured state only after a gap or a stop. Where
a follower plays timestamped points, as NOVA's does, the usual remedy is on the follower: a
speed scale that slows its clock (JTC's `scaling_factor`), with joint limits applied by one
uniform scale where the kinematics are.

**Measured** on a virtual UR10e (client over a network with 45 ms round trip, Quest mock, state
packets every 8 ms on the server clock, two runs each). The UR10e reports `auto_limits` with a
TCP velocity of 1500 mm/s, the default already, and no TCP acceleration or rotation limits; joint
velocities 2.08 rad/s (j0, j1) and 3.13 rad/s (j2 to j5), joint accelerations 40 rad/s². So in TCP
mode the change only lowers the speed cap to 1275 mm/s, and runs with and without it look alike
(position error 27 to 38 mm rms, ~190 to 210 mm at most, either way).

What binds instead are the joints. In the fast script joints 0 and 3 run at their velocity limit
for 40 to 50 samples a run (18% of the time), and the TCP never exceeds about 1 m/s although the
spring allows 1.5 m/s. Joint accelerations top out at 15 rad/s² (j0, j1) and 22 rad/s² (j2 to
j5): the follower's own cap of `v_max / 0.14 s`, not the 40 rad/s² the description reports. Even
the slow script reaches those acceleration caps and joint 1's velocity limit.

With the TCP limit lowered on the controller (a virtual UR10e created from the default
configuration with every `*_MAX_TCP_VELOCITY` set to 400 mm/s), the limit binds and the cap helps:
up to the pause below, position error 13 to 14 mm rms (32 to 48 mm at most) against 18 to 20 mm
(60 to 72 mm) without it. NOVA's follower holds the TCP at 400 mm/s on its own, but the same
setting limits the elbow, and every run with the spring at 85% or 50% of the limit ended after
about 3 s, at the zigzag, with `Jogging paused: singularity (Elbow linear velocity 428.8 exceeds
limit 400)` in a pose far from any singularity. At 50% the spring asked for at most 200 mm/s
and the TCP still reached 269 mm/s: the follower's catch-up exceeds the path's speed by about a
third. Only 25% finished the script. NOVA pauses on the elbow limit instead of slowing down, and
the client cannot see the elbow's speed.

**Consequences.** In TCP mode the joints' limits are not on the client's path: near a
singularity or at full reach a joint can still saturate and overshoot. The fixes are outside
this module: IK per target and the spring in joint mode (what UR's TCP mode does), or uniform
joint scaling and a speed scale in NOVA's follower. A robot that reports lower limits than the
defaults now moves slower in teleoperation, by design. In joint mode the reported joint
accelerations (40 rad/s² on the UR10e) are above what NOVA's follower allows (`v_max / 0.14 s`),
so they do not cap the spring's acceleration either.

**Revision 2026-12-02: joint accelerations the follower tracks.** For joint targets, `SpringServo`
(the renamed `ServoHorizon`) now caps each joint's acceleration at `acceleration_fraction` (0.5)
of the lower of the reported limit and what NOVA's follower allows, `v_max / 0.14 s`, as
`CartesianServo` does (ADR 0024); before, 0.85 of the reported limit (40 rad/s² on a UR10e,
against the follower's 15). Measured on virtual robots, joints 0-2 jumping back and forth
(0.3 / 0.2 / 0.2 rad every 0.4 s), one run each: on a Yaskawa GP7 the joints tracked the path
sent at 0.0032 rad rms instead of 0.17 (measured speed above the path's 0.6 instead of
3.2 rad/s). On a UR10e both stayed about 0.14 rad behind: the path moved the TCP at 2060 mm/s,
NOVA held it at its 1500 mm/s TCP limit, and the arm caught up afterwards. Joint targets can
still break the TCP's and the arm's Cartesian limits, which only the kinematics see
(`CartesianServo`).
