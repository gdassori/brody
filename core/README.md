# core

C library: kinematics, gaits, posture, states, safety. Portable C11, no heap, no input/output; it also runs on the PC through `emu/brodylib.py`.

Filled by tasks 2.3 (kinematics), 2.4 (posture), 2.5 (gaits) of [the plan](../docs/campaign/tasks.md).

## Leg kinematics (`include/brody/kin.h`, `src/kin.c`)

Task 2.3. Millimetres and radians, single-precision `float`, no heap, no input or output. Tested by `test/kin_test.c` (`make -C core test` prints `ik_roundtrip: PASS`) and against the design drawing by `emu/tests/test_kin_vs_drawing.py`.

**Frame.** Body frame: x forward, y left, z up. The origin is the centre of the body in the horizontal plane, at the height of the femur axes: a standing foot is at z = -80 mm, and the kinematics does not depend on the posture. Legs are indexed as in `brody_legs[]` of `params.h` (by leg number: L1, R1, L2, ...).

**Signs.** Direction of the leg in the horizontal plane = mount angle + coxa angle, measured from the sideways axis (+y for a left leg, -y for a right leg) towards the front; a positive coxa angle turns the foot forward. Femur angle: 0 horizontal, positive up. Tibia angle: from the line of the femur, negative = folded down; the knee is always up. Horizontal reach from the coxa axis is `coxa + femur cos f + tibia cos(f + t)`, height above the femur axis `femur sin f + tibia sin(f + t)`. A foot behind the coxa axis (negative reach) is possible; the inverse solves it with the leg pointing the other way when the coxa limits require it.

**Functions.**
- `brody_leg_fk(leg, q, &points)`: the mount, the femur axis, the tibia axis (the knee) and the foot, in the body frame.
- `brody_leg_ik(leg, &foot, q)`: the three angles for a foot position, knee up.
- `brody_leg_within_limits(q)`, `brody_leg_clamp(q)`: against `[limits]` of `params/robot.toml`.
- `brody_servo_step_from_angle(leg, joint, rad)`, `brody_servo_angle_from_step(leg, joint, step)`: 4096 steps per turn, zero at `[servo] zero_step` (2048), direction from `servo_sign` of each leg (all +1 until the first assembly, task 4.2). A step is limited to 0..4095.

**Status codes** (`brody_kin_status`), checked in this order by the inverse: `BRODY_KIN_BAD_INPUT` (NaN or infinity, a leg index out of range, a null pointer), `BRODY_KIN_TOO_FAR` (beyond femur + tibia from the femur axis), `BRODY_KIN_TOO_NEAR` (nearer than |femur - tibia|), `BRODY_KIN_COXA_LIMIT`, `BRODY_KIN_FEMUR_LIMIT`, `BRODY_KIN_TIBIA_LIMIT` (reachable, but a joint would leave its travel; when several do, the lowest joint is reported). On `BRODY_KIN_OK` the angles are inside the limits. On a limit status the output holds the finite angles that were found (the caller may clamp them); on any other status the output is left untouched. A NaN never comes out.

## Posture, sequences and states (`include/brody/posture.h`, `core.h`, `src/posture.c`, `core.c`)

Task 2.4. Tested by `test/posture_test.c` (`posture: PASS`) and `test/states_test.c` (`states: PASS`). Its numbers are in the `[posture]` section of `params/robot.toml`; each is a choice of this task (the design gives none) until gate A or the real servos say otherwise.

**Posture.** The feet have neutral places on the floor: from each coxa axis, the standing reach (`foot_reach`) along the mount direction. A pose is the height of the femur axes above the floor, roll, pitch and yaw (right-hand rule about the body axes, applied as yaw, pitch, roll; positive roll lifts the left side, positive pitch puts the nose down) about the centre of the body, with no horizontal shift. `brody_posture_angles` puts the feet at given world places, `brody_posture_check` does it for the neutral places and also refuses a pose whose belly would come nearer to the floor than `belly_clearance_min`. Status: `BRODY_POSTURE_OK`, `BAD_INPUT`, `OUT_OF_REACH`, `JOINT_LIMIT`, `BELLY`; on a refusal the angles are untouched. The range that came out, tested on a grid: height 70 to 110 mm (standing 80), roll, pitch and yaw within 0.2 rad, all combined. Alone, from the standing height: roll up to about 0.48 rad, pitch up to about 0.56 rad, height 30 to 140 mm (the belly clearance and the limits decide).

**The sequence.** `brody_sequence_goals(u, q, &height)` gives the 24 goals at time `u` (0 to `brody_sequence_duration()`, 4.8 s). At `u = 0` the body lies on its belly (femur axes at 20 mm, feet at the rest reach). Then the legs of bus A, then those of bus B, each lift a foot (20 mm), move it to the standing reach and set it down, while the body stays on its belly: a foot moves sideways only while it is in the air. Then all the feet push down together and the body rises to the standing height. Every segment is a polynomial profile (10p^3 - 15p^4 + 6p^5), zero speed and acceleration at both ends. Sitting down is the same function run backwards. The foot lift is 20 mm, not the 30 of `foot_lift`: at 25 mm a joint leaves its travel near the standing reach.

**Step function.** The caller owns a `brody_core`. `brody_core_init` (rest, torque off). `brody_core_event(core, &ev)` between steps: the commands `stand`, `sit`, `stop`, `twist`, `pose`, and the events of the body: twist timeout, link lost, battery low, edge, servo fault, bus fault, tipped, fault cleared; it returns `BRODY_EVR_ACCEPTED`, `IGNORED` (nothing to do in this state) or `REFUSED` (no change of state). `brody_core_step(core, dt, &in, &out)` every control period: `in` has the 24 angles read and a `valid` flag; `out` has the 24 goals, `torque`, `state`, `moving`, at most one `report` code, the planned `height_mm` and the `pose`. Joint index = 3 * leg + joint. A pending report waits its turn (queue of four, one per step). The only timer is standing still (`idle_timeout`, 300 s, `core.idle_timeout_s`); the timers of the messages live in `body/`.

**States.** `rest`, `standing up`, `standing`, `walking`, `sitting down`, `fault`; the rows of the design table are named in `test/states_test.c` (rows 1 to 8), and a matrix of 16 events in 6 states checks every other cell. Torque is on from the start of `standing up` to the end of `sitting down`; off in `rest` and `fault`.

**Standing up.** `stand` in `rest` is taken at the next step, which has the angles: if they are not valid (or not finite) it does not start, the torque stays off, and it reports `BRODY_REPORT_STAND_REFUSED`. Otherwise the torque comes on with the goals equal to the present angles, which move to the rest pose in a smooth step of at least `engage_time_min`, longer if the angles are far (so that no joint goes faster than `joint_speed_fraction` of the no-load speed); then the sequence. `pose` moves are planned the same way, at least `pose_time_min`. Walking: the feet stay at their standing places. **Hook for task 2.5:** the static function `gait_feet` in `core.c` gives the foot targets from `core->twist` and says whether every foot is down at its place; replace its body.

**Rules where the table is silent.**
- `sit` or a low battery or a lost link while `standing up`: the sequence turns back by the way it came (the speed of its time ramps through zero in `reverse_ramp_time`), so no foot is dragged; it ends in `rest` with the torque off. During the first engage (nothing has moved) it goes straight to `rest`.
- `sit`, a low battery or a lost link while `walking`: the twist is cleared and the body sits as soon as the gait says every foot is down (at once today). Further twists are ignored until then. A fault does not wait: the sitting down starts at once.
- `sit` while `sitting down` or at `rest`: ignored. `stand` while up, rising or sitting down: ignored (after it has sat, ask again). `stand` in `fault`: refused, with `STAND_REFUSED`.
- `stop`, a zero twist, a twist timeout: only `walking` reacts; elsewhere ignored. `stop` does not interrupt a sequence (feet on the floor already; finishing it is the safe way).
- `pose` is accepted only in `standing`; anywhere else it is refused with `POSE_REFUSED`, and also when it, or one of four points of the way to it, is outside the limits, out of reach or too near the floor: the previous pose stays. A pose moves smoothly. A `sit` with a pose applied first brings the pose back to the standing pose, then sits.
- Edge or obstacle: only while `walking` (to `standing`, with the report); ignored elsewhere. A low battery, a lost link at `rest`, in `sitting down` or in `fault`: ignored.
- Faults: `servo fault` and `bus fault` from `rest` go to `fault` at once; from any other state the body sits down (a `standing up` turns back) and ends in `fault`. A fault event in `sitting down` makes it end in `fault`. A fault event in `fault` only notes the cause. `tipped` from any state: `fault`, torque off at once, goals held. The cause is noted by the fault and tipped events and cleared by `fault cleared`; `sit` in `fault` is refused with `SIT_REFUSED` while it is noted, and leads to `rest` after it is cleared (the cause clearing alone does not leave the fault). A sit in `fault` takes the goals to the rest pose without a sequence: the operator must have put the body on its belly.
- Standing still: the timer runs only in `standing` with no change of pose, and starts again on every pose, on every return from `walking`. At the end: report `IDLE_TIMEOUT`, then sitting down.
- `moving` is 1 in `standing up`, `sitting down`, `walking` and while the pose changes.

**Units.** The core takes millimetres, radians and seconds; `twist` is in mm/s and rad/s and the height of a pose in mm: the protocol layer of `body/` converts from m/s and m.
