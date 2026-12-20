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
