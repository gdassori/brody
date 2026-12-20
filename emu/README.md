# emu

The emulator: fake servos, buses and floor, scenarios, runs. `brodylib.py` loads the real C code (built as `build/libbrody.so`) into Python; `make -C emu shared` builds it. The site is in `site/`, the tests in `tests/`.

## The format of a run

A run is a folder with `run.json`, `trace.json` and `console.log`; the contract is [`docs/campaign/run-json.md`](../docs/campaign/run-json.md) (task 2.9).

```
python emu/check-run-json.py RUN_DIR              # exit 0 if valid, else one line for each problem, naming the field
python emu/check-run-json.py --same RUN_A RUN_B   # exit 0 if the runs are the same outside the volatile fields
python emu/site/make-fixture.py OUT_DIR --variant walk   # a synthetic run, for the tests of the site
```

Standard library only. The tests are `emu/tests/test_contract.py`, part of `make check`.

Filled by tasks 2.10 (fake servos, below), 2.12 (the emulated body), 2.16 (live) of [the plan](../docs/campaign/tasks.md).

## The fake servos and the fake bus (task 2.10)

| File | What it is |
|---|---|
| `clock.py` | The virtual clock: whole microseconds, moved only by the emulator, with scheduled events (`run_until`, `run_next`). Nothing in the fakes reads the clock on the wall. |
| `bus.py` | One half-duplex wire. A byte takes 10 bits at the baud rate of the model (10 us); every device hears every byte when it has gone; bytes of two devices that overlap in time are damaged (the XOR of the two, then a fixed mask). The wire counts bytes, packets and damaged bytes, keeps the log of what was heard (the thing two runs with one seed must agree on) and measures an exchange (`exchange_begin()`, `exchange_end()`). `Wire.host` is the host end: `write()` queues bytes from the present time behind the host's own earlier bytes, `read()` returns what has arrived, nothing waits. It does not hear its own bytes by default (`hear_own=False`): the bus adapter is a buffer that does not echo, and the maker's library does not skip an echo. |
| `servo.py` | The fake STS3215: the memory table, the packets (ping, read, write, reg-write and action, sync write, sync read), the motor, the load, the protections, the heat. `build_servos()` makes the 24 of the model; `start_stepping()` steps them every 1 ms of virtual time. |
| `faults.py` | Faults by time or by call: a silent servo, a leg without power, a noisy line, a low supply voltage, a servo at its temperature limit. |
| `ftport.py` | The port for the maker's Python library: a `PortHandler` subclass whose serial object is the host end of a wire and whose clock is the virtual one. |

The maker's library is copied unchanged under [`third_party/FTServo_Python`](../third_party/FTServo_Python/README.md); `tests/test_ftservo_unchanged.py` fails if a file is edited. The adapter does not patch it: `VirtualPortHandler` overrides `setupPort` (no real serial port) and `getCurrentTime` (the library counts its timeouts in ms; here they are virtual ms). `VirtualSerial.read()` moves the virtual clock to the next event, and no further than the end of the library's own timeout, so a silent servo costs the library its timeout in virtual time and nothing on the wall.

**Real in the fake servo** (checked against the library by `tests/test_servo.py`): the addresses, widths and signs of the registers, the bytes of every packet and the checksum (a wrong one is ignored, a packet for another number is ignored), the broadcast number (writes reach every servo, nobody answers), the answer of the error byte, the lock of the EPROM, the sign-magnitude of position and speed; every number of the servo (stall torque, no-load speed, currents, limits, protection times, supply range, thermal constants) comes from `model.json`.

**Estimates** (named constants marked `estimate`, or marked so in the parameter file): the answer delay (0.3 ms, in the model) and the rule that servo k of a sync read starts one delay after the end of the answer before it; the thermal constants and the winding resistance (model); the model number 777; the unit of the acceleration register (100 steps/s^2), of the current register (6.5 mA) and of the load register (0.1 % of the maximum torque); the address 65 of the status byte; the torque that a limp joint resists (0.3 kg.cm); how fast a joint yields above the stall torque (in proportion to the excess, up to the no-load speed); a goal time that wins over the goal speed; a protection that switches the torque off and is cleared by a new position command; the temperature trip clearing below the operating maximum; a gap of 1 ms that makes a servo drop a half packet. The temperature of a run is good for comparing two gaits, not for saying how hot a servo gets.

Not in the fake servo: the play of the gears, the voltage drop under load (the emulator gives the supply voltage to each servo), the baud-rate register (stored, not obeyed), wheel mode, reset and offset calibration.

## The first floor (task 2.12)

`floor.py`: a quasi-static world. From the 24 joint angles it says how the body rests on the floor, where it goes, which points carry how much and what each joint feels. It never integrates a force over time; the five steps are those of [`docs/emulation.md`](../docs/emulation.md#the-first-floor). NumPy is the only dependency (pinned in `requirements.txt`). The tests are `tests/test_floor.py` (run with `-s` to see the numbers).

```python
import floor
fl = floor.QuasiStaticFloor()        # the model of emu/model.json
state = fl.step(angles)              # 24 angles in radians, index 3*leg + joint, as the core; dt is accepted and unused
```

`Floor` is the interface (`reset()`, `step(angles, dt=None) -> FloorState`); the second floor will sit behind it. Lengths are millimetres, angles radians, forces newtons; the room has x forward, y left, z up, origin on the floor; the order of the rotations is that of `trace.json` (yaw, pitch, roll).

| Field of `FloorState` | Content |
|---|---|
| `pose` | `x, y, z, yaw, pitch, roll` of the centre of the underside of the lower plate; `z` is its height (60 mm standing); yaw is continuous |
| `corners`, `head`, `legs` | in the room: the four corners of the belly (front left, front right, rear right, rear left), the centre of the head, and for each leg `coxa`, `femur`, `tibia`, `foot` (8 x 4 x 3) |
| `touch_feet`, `touch_corners` | which points are within 1 mm of the floor |
| `foot_force`, `corner_force` | vertical force on each point, N |
| `scrub` | for each foot, mm: how far the fitted body leaves it from where it is held |
| `joint_torque` | 24 values, kg.cm, `3*leg + joint`: the floor's torque on the joint, as `Servo.set_external_torque` wants it. Positive pushes the servo towards larger positions: it is the torque about the joint axis in the direction of a positive joint angle, times `servo_sign` |
| `com`, `support`, `margin` | centre of mass in the room; the polygon of the points that touch (counter-clockwise, on the floor); the distance of the projection of the centre of mass from its edge (negative outside, and for a polygon of fewer than 3 vertices) |
| `tipped`, `slipped`, `belly_touched`, `events` | the events of this step: the body tips, a foot slips (leg indices), a belly corner starts to touch; `events` has them in words. `belly_touching` is the level |

**How the rest pose is found.** The body is a rigid set of 12 points: the eight feet and the four corners of the belly. Every plane through three of them that has no point below it is a resting plane of their convex hull; it is a pose of rest if the centre of mass projects into the polygon of the points within 1 mm of the plane. The height, roll and pitch follow from the plane. Among the poses of rest the nearest to the pose of the step before is taken. If the nearest resting plane is not a pose of rest, the body tips onto the nearest one that is (and the event is raised, unless the change of pose is under 2 mm in the measure of the constants below). **Step 3** is a weighted least-squares fit (closed form) of a shift and a turn in plan to the points held; the weight is the force of the last step. A foot that slips (scrub over 3 mm) holds from where it is after the event. **Step 4** is the smallest sum of the squares of the forces (divided by a stiffness, below) with the sum of the weight, the balance about the centre of mass and no force below zero, solved by Newton's method on the dual. **Step 5** is the torque of the foot force and of the weight of each part of the leg on the joints it hangs from.

**What it knows and what it does not.** It knows the geometry, the masses, the 1 mm of give at a contact and the unilateral contact. It does not know inertia, impacts, friction, the stiffness of the legs or the play of the gears. A rigid body on more than three points has no single answer: the floor takes the most even sharing. Consequences worth knowing: a leg a few millimetres short does not make the body lean, its foot just stops touching and its load goes to the others; a foot commanded below the floor lifts the body (the floor does not give); the body can rest on a point only if its angles say so. `joint_torque` is the torque needed to hold the pose, not what a moving servo would show. The torque on a femur joint is about 27 % lower than the number of "Torque" in `design.md`, because the leg's own weight (the design leaves it out) takes part of the foot's load off the joint; the foot force alone matches it.

**Estimates** (named constants in `floor.py`, marked `estimate`): the slip threshold (3 mm); the stiffness of a belly corner against a foot (20), which puts the load on the belly when it lies on the floor with its feet; the centre of mass of the body (23 mm above the underside, at the centre in plan); the head sits on the upper plate; a leg part weighs at the middle of its segment, servo included; the largest tilt looked for (60 degrees); the measure of the distance between two poses (100 mm per radian) and the smallest change of pose called a tip (2 mm in it).
