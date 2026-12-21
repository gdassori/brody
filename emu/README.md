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
| `faults.py` | Faults by time or by call: a silent servo, a leg without power, a noisy line, a low supply voltage, a servo at its temperature limit. (The fault of a hose that leaks is `World.leak_hose`: see "The fake senses".) |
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
| `pose` | `x, y, z, yaw, pitch, roll` of the centre of the underside of the lower plate; `z` is its height (60 mm standing, less the give of the feet: `feet.squash`); yaw is continuous |
| `corners`, `head`, `legs` | in the room: the four corners of the belly (front left, front right, rear right, rear left), the centre of the head, and for each leg `coxa`, `femur`, `tibia`, `foot` (8 x 4 x 3) |
| `touch_feet`, `touch_corners` | which points carry (push with more than 2 % of the weight) |
| `foot_force`, `corner_force` | vertical force on each point, N |
| `scrub` | for each foot, mm: how far the fitted body leaves it from where it is held |
| `joint_torque` | 24 values, kg.cm, `3*leg + joint`: the floor's torque on the joint, as `Servo.set_external_torque` wants it. Positive pushes the servo towards larger positions: it is the torque about the joint axis in the direction of a positive joint angle, times `servo_sign` |
| `com`, `support`, `margin` | centre of mass in the room; the polygon of the points that touch (counter-clockwise, on the floor); the distance of the projection of the centre of mass from its edge (negative outside, and for a polygon of fewer than 3 vertices) |
| `tipped`, `slipped`, `belly_touched`, `events` | the events of this step: the body tips, a foot slips (leg indices), a belly corner starts to touch; `events` has them in words. `belly_touching` is the level |

**How the rest pose is found (task 2.24, the give under the feet).** The 12 points (the eight feet, the four corners of the belly) are springs that only push: `f = k * max(0, d)`, `d` how far the point is below the ground under it, `k` of a foot the eighth of the weight over `feet.squash` (the parameter file; an estimate, 1 mm = the bulb), `k` of a corner 20 times that. The pose of rest `(h, roll, pitch)` is the one with `sum f = W` and the moments of the forces about the centre of mass zero (`_balance`: the residual and its exact Jacobian; `_newton`, at most 40 rounds from the pose of the step before; off a ramp a step is accepted only if the energy of the springs plus the potential of the weight goes down, so a body on two feet falls onto a third instead of stopping at the unstable balance; on a ramp, where the residual is not a gradient, only if the residual does). A carpet is a second spring in series, `f = max(ke d, k (d - limit))`. If no pose of rest is found near the one before, or the pose jumps by 10 mm in the measure of the constants below, the body tips onto the nearest resting plane of the rigid points (`_rest`: every plane through three points with no point below it; the nearest whose centre of mass is above the polygon of the points within 1 mm) and the springs settle from there; the event is raised. A point touches (carries, holds the floor) when its force is over 2 % of the weight (`TOUCH_FORCE`); the support polygon takes every point that pushes at all (over a millionth of the weight), so the centre of mass is in it whenever the body is at rest. **Step 3** is a weighted least-squares fit (closed form) of a shift and a turn in plan to the points held; the weight is the force of the last step. A foot that slips (scrub over 3 mm) holds from where it is after the event. **Step 4** is the forces of the springs themselves. **Step 5** is the torque of the foot force and of the weight of each part of the leg on the joints it hangs from.

**A ramp, and a hand (task 2.19).** `floor.set_ramp(angle, axis)` (`Sim.set_ramp(degrees, axis_deg)` in a script) makes the floor a plane inclined by `angle` about a horizontal axis at `axis` from x (for 0 the +y side rises). The frame of the run stays the plane of the floor, so the run format, the views and the site need no change: the pose in the trace is still the pose against the floor. What changes is where up is in that frame: the feet carry the part of the weight that is normal to the plane (`W cos(angle)`), the centre of mass is judged where it falls along gravity on the plane (it shifts downhill by its height times `tan(angle)`), the part of the weight along the plane is taken by the feet in proportion to their load and shows in the torque of the joints, and `FloorState.att` is the roll and pitch of the body against true vertical, which is what the inertial sensor reads (the roll and pitch of `pose` when the floor is level, bit for bit). What it does not do: the feet never slide down (there is no friction limit, so any angle holds; the slip event is still only the scrub of a held foot), nothing falls or rolls, and there is no sway while the body turns. The scenario writes one event of the environment ("the floor is a ramp of 10 degrees..."); drawing the ramp is another task. `floor.hold_pose(roll, pitch)` (`Sim.turn_over`, `Sim.put_back`) forces the pose of the body as if someone lifted and turned it: held 30 mm clear of the floor at that roll and pitch, the feet carry nothing, the joints feel nothing, no tip or slip is raised, and the floor remembers where the body was, so that `release` puts it back as it stood.

**What it knows and what it does not.** It knows the geometry, the masses, the give of a foot (one spring, the same at every load) and the unilateral contact: a foot short of the others carries less, a foot that is long loads more and the body leans; the body stands `feet.squash` lower than a rigid one, and on four feet twice as much. It does not know inertia, impacts (a foot lands without bouncing), friction (a foot never slides while it carries: the slip is the scrub of a held foot over a threshold), the play of the gears as anything but the same spring, or a bulb that gets stiffer as it squashes. Consequences worth knowing: a leg short of the others by 1 mm or so carries less, not nothing, and one short by more than the give carries nothing; the sensed touch of a foot comes later than the floor's first contact, because the pressure has to rise over `feet.touch_on`; on uneven ground the body rests on all the feet that reach the ground, not on three. `legs` of a state has the foot where the leg's angles put it, a millimetre or more under the floor when it carries; the trace (`run.py`) draws a foot that touches where its bulb meets the ground, so that the give is not drawn. `joint_torque` is the torque needed to hold the pose, not what a moving servo would show. The torque on a femur joint is about 27 % lower than the number of "Torque" in `design.md`, because the leg's own weight (the design leaves it out) takes part of the foot's load off the joint; the foot force alone matches it.

**Estimates** (named constants in `floor.py`, marked `estimate`): `feet.squash` of the parameter file (the give of a foot); the force over which a point touches (2 % of the weight) and the jump of the pose that is a tip (10 mm in the measure below); the slip threshold (3 mm); the stiffness of a belly corner against a foot (20), which puts the load on the belly when it lies on the floor with its feet; the centre of mass of the body (23 mm above the underside, at the centre in plan); the head sits on the upper plate; a leg part weighs at the middle of its segment, servo included; the largest tilt looked for (60 degrees); the measure of the distance between two poses (100 mm per radian) and the smallest change of pose called a tip (2 mm in it).

## The world of the body (task 2.12)

`world.py` is the loop of the emulator: one virtual clock, the two fake wires, the 24 fake servos, the fake leg hub (the switch of the servos' power and a fuse for each leg) and the C body of `body/`, loaded through `brodylib.py` with its five functions as `ctypes` callbacks. The clock goes from event to event: a byte arriving, the servos' step every 1 ms, the floor's step every 5 ms, the time the body asked for, and the body is also called 100 us after bytes reach its port (an estimate of the interrupt). A minute of standing takes about 3 s of real time. Nothing reads the clock on the wall: the same script gives the same bytes on both wires.

```python
w = world.World()                   # servos on their belly, power off
w.send("hello", version=1); w.keep_alive(); w.send("stand")
w.run_while(lambda w: w.state() == "standing", limit_s=15)
w.send_at(t_us, "twist", vx_m_s=0.05)
w.faults.silence(33); w.blow_fuse(3); w.faults.noise("A", 0.0002, rng=w.rng)
w.run_for(60)
```

What it records, for the run writer: `w.timeline` (the messages in and out, the power switch; `w.all_timeline()` adds the scripted faults) and `w.series` (every 50 ms: state, voltage, torque, power, overruns, the exchange of each bus counted on the wire, the failed packets of each bus, and load, current, temperature and position of each servo). `w.wire_bytes()` is the bytes of both wires with their times.

**The hook for the floor.** `World(floor=f)`: `f(angles)` is called every 5 ms of virtual time with the 24 joint angles in radians as the servos really are, index `3 * leg + joint` (the order of `brody_legs[]`, the same as the core's). It returns `None`, or 24 torques in kg.cm (positive towards larger positions), set with `Servo.set_external_torque` on joint `3 * leg + joint`. With no floor the servos carry no load.

**Two things made faster, and checked.** `FastWire` is `bus.Wire` at the cost of a packet and not of a byte (about 1.7 million bytes in a minute): the same timing, collisions, noise, counters and exchange measure, a packet delivered once at the end of its last byte, the servos not hearing one another's answers, and the packets of the host framed once for the 12 servos of a wire. `test_fast_wire_is_the_plain_wire` runs the same traffic (with a silent servo, a collision and noise) on both wires and compares the bytes, the counters and every servo's table. A servo that has nothing to do (at its goal, no load, no protection running) is stepped every 20 ms, and wakes at once when it is written to or touched (`World(sleepy_servos=False, fast=False)` turns both off).

## The fake senses (task 2.18)

`senses.py`: eight fake pressure sensors and one fake inertial sensor, fed by the floor on the virtual clock at their own rates (the feet 40 samples a second, the eight together; the inertial sensor 100). `World(floor_state=f)`, with `f()` the latest `FloorState`, gives the body a machine with `sense`; the `Sim` of `scenario.py` does it. Without `floor_state` the machine has no senses (`sense` null) and the body is as before.

- **Pressure.** `kPa = (1 - wall share) x vertical force of the foot / area`, cut at 40 kPa, plus the reading the sensor has with no load (`offset`, its own for each sensor), a slow drift (a random walk) and noise; turned into signed counts, clipped at the end of the scale.
- **Inertial sensor.** The true roll, pitch and yaw of the floor plus a fixed bias and noise (the yaw also drifts), the turn rates (the change of the pose between two samples) and the direction of gravity. The first floor has no dynamics, so there are no accelerations beyond those of a slow body.
- **The noise** comes from a random stream of its own, seeded from the seed of the run, so that nothing else in a run changes (a test compares the bytes on the wires with and without senses); two runs with one seed give the same readings, another seed other noise.
- **The fault.** `w.leak_hose(leg, at=t_us)`: from then on the pressure of that foot falls to zero with a time constant of `feet.leak_tau` (0.5 s), whatever the load.
- **The inertial sensor reads against true vertical** (`FloorState.att`), so on a ramp it reads the ramp. `w.stop_imu(at=t_us)` makes it give no new samples (the body is left with an old reading and its age grows); `w.start_imu()` brings it back.
- **Reading what the body senses.** `w.body.senses()` is the status of the senses (touch as sensed, pressures, trust, centre of pressure, attitude); the telemetry in `w.timeline` carries the same, ten times a second.

The numbers are `[feet]` and `[imu]` in `params/robot.toml`.

**In the run (task 2.18, part b).** `senserec.py` keeps what the body senses next to what the floor says (a row every 5 ms, a frame every 50 ms); `run.py` writes it as the block `senses`, the series `pressure_*`, `cop_*`, `roll_sensed`, `pitch_sensed`, the trace fields `touch_sensed`, `trusted`, `cop_sensed`, `pressure_sensed`, `at_end_of_scale` and the events `sensor of foot X is not trusted` / `is trusted again` ([the contract](../docs/campaign/run-json.md#the-senses)). The checks `touch-sensed`, `cop-sensed` and `attitude-sensed` are in `scenarios/sensing.py` (`walk_2m` has them); the scenario `hose_leak` makes the hose of one foot leak and checks that the sensor is found within a second (`python emu/run.py --scenario hose_leak --check`). `Body.set_gait(wave)` in `brodylib.py` chooses the wave gait for a test (no message of the link does it yet).

## Running a scenario (task 2.12)

```
python emu/run.py --scenario stand_sit --check          # one line for each check, then the folder; exit 0 if all passed
python emu/run.py --scenario servo_silent --seed 3 --out /tmp/r --started 2026-12-20T08:00:00Z
python emu/run.py --scenario servo_silent --param servo=23 --check   # --param KEY=VALUE (a number, repeatable): the silent servo of servo_silent (default 22; 21, 23, 32 are tested)
python emu/run.py --scenario leg_stuck --check          # the three servos of one leg silent: the margin is reported, not judged
make -C emu runs                                        # all six scenarios into build/runs/ (the Makefile's `check` does this, then builds the site with them)
```

`run.py --scenario NAME [--seed N] [--out DIR] [--floor quasi-static] [--started ISO_TIME] [--id ID] [--url URL] [--commit SHA] [--branch NAME] [--check]` runs the C body in the world of `world.py` with `floor.py` under it, without a display, and writes the folder of [the contract](../docs/campaign/run-json.md) (default `build/runs/<run id>/`, the id being `local-<start time>-<scenario>`), then validates it with `check-run-json.py`. A `skip` is not a failure; with `--check` the exit status is 0 only if no check failed and the folder is valid (1 otherwise); `--floor mujoco` says that the second floor is task 2.6 and exits 2. The same scenario and seed give the same `trace.json` byte for byte, and the same `run.json` once `--started` is fixed. A run of 14 s of emulated time takes about 5 s. `--id`, `--url`, `--commit` and `--branch` are what CI gives to name its own run (`--id` replaces `local-<start time>-<scenario>`; `--url` fills `run.url`, `null` otherwise).

**In CI and on the PC** ([the whole story](../docs/emulation.md#ci-and-the-replay-of-its-runs)):

```
CI_ID=ci-1-1 make -C emu ci-runs                        # what CI runs: every scenario, each into build/runs/<scenario>, the run id is CI_ID-<scenario>; red if one check failed
python emu/run-summary.py build/runs                    # the table of the checks of each run, in Markdown (CI puts it in the summary of the job)
make -C emu site-from-runs RUNS_IN=$PWD/build/runs SITE_OUT=$PWD/build/x   # a site from these runs alone, checked
make replay RUN=<n>                                     # top level: the runs of the CI run <n> (the number in .../actions/runs/<n>), in a local site
make replay-local                                       # the same with build/runs, no network
python emu/site/publish.py --site-repo PATH_OR_URL --runs DIR [--push] [--keep 100] --no-browser   # the publication to gh-pages, without GitHub (a dry run without --push)
```

**What is wired under the body.** Every 5 ms of virtual time the floor is given the 24 angles of the fake servos and its torques go back to them as external torque; every 50 ms its state is kept for the trace (the trace is in whole tenths of a millimetre and hundredths of a degree, written by `runfmt.py`, the one encoder of the fixture and the emulator). The servos' supply voltage follows a battery: 12 V (the nominal voltage of the model) minus 0.15 ohm times the total current (`BATTERY_RESISTANCE_OHM` in `scenario.py`: an estimate, nothing measured it). The series `state` has the number 5 for `fault`, which the contract (0 to 4) does not list.

**Walking (task 2.5).** `walk_2m` walks 2 m straight at the top speed of the tetrapod (a `twist` every 0.2 s, steered by `sim.pose()` until the floor says 2 m), `turn_360` turns on the spot at the top rate until the heading has changed by 360 degrees; both then send a zero twist, wait for `standing`, and sit. Their shared checks are in `scenarios/walking.py`. Each takes about 15 to 20 s of real time. On this floor the coxa servos show no load (the feet never slip, so the floor has nothing to push the coxa with): the gate A numbers of the coxa are not meaningful before the second floor.

## Scenarios of the balance (task 2.19)

`slope_10`: ramp of 10 degrees about an axis 30 degrees from x, so that the levelling has both axes to turn; the body stands up, levels itself, stands for 10 s and sits. Checks: the sensor feels the ramp, the sensed attitude is within 2 degrees of level 5 s after the end of the standing up and until the sit, the true attitude is too (0.5 degree more for the bias of the sensor), the centre of mass is at least 20 mm inside the polygon, no tip and no slip, no foot moves by more than 1 mm in the room while the body levels, the levelling does not give up. `tipped`: the environment turns the standing body to roll 120 degrees and pitch 10 (`sim.turn_over`), the torque of every servo must be off within 0.5 s (read from the 24 servos, not from the status of the body), the state is `fault` with the fault `tipped`, a `sit` sent in it is refused, and after `sim.put_back()` and a `sit` the body goes to `rest` and stands again. It does not show a fall: the pose is forced the instant the script says so.

## Uneven ground (task 2.20)

`ground.py` describes the ground: `Sill(x, width, height)`, `Step(x, height)`, `Ramp(x, angle, length=None)`, `Carpet(x, width, stiffness, limit)` (mm, degrees, N/mm; each is a band across the path, the heights add up), and `Ground([...])` with `height(x, y)` (the rigid height, mm), `kind(x, y)` (`rigid` or `soft`), `softness(x, y)`, `faces()` and `describe()` (the pieces in metres and degrees, as `run.json` writes them in `ground`). A scenario gives its ground as `GROUND = ground.Ground([...])` (or `Sim(ground=...)`); with none, nothing changes. `floor.py` rests each foot and each belly corner on the height of the ground under it; see [the first floor](../docs/emulation.md#the-first-floor) for how, for the events (`early_touch`, `hit`, `no_touch`, `tilt`, `com_out` in `FloorState.ground_events`, collected by the `Sim` in `sim.ground_events`, and their words in the timeline) and for what it still cannot know: impacts, friction, a foot stopped by a face. The run format is in [run-json.md](../docs/campaign/run-json.md#the-ground).

The scenarios `sill_15` (a sill 15 mm high and 30 mm wide at 0.3 m), `step_20` (a step up of 20 mm at 0.3 m) and `ramp_10` (flat, then a ramp of 10 degrees from 0.3 m) walk 0.8 m with the gait as it is. They share `scenarios/uneven.py`: nine checks that count (they always pass; their figures are the baseline for task 2.21), five that the reflexes are meant to make pass (no tip, within 5 degrees of level, margin of at least 20 mm, scrub under the threshold, speed at least half of the flat one; each is a pass where it holds today and a `skip` that says "known to fail without reflexes" where it does not), and the usual ones of the joints, the bus and the loop. `--param flat=1` takes the ground away, to measure the flat walk of the same script (the 66.9 mm/s that the speed is compared with).

## Writing a scenario

A scenario is a file of a few dozen lines in `emu/scenarios/`: a `NAME`, a `script(sim)`, and `CHECKS`, a list in the order of the table. `stand_sit.py` and `servo_silent.py` are the models; `scenarios/common.py` holds the checks every scenario has.

```python
from scenario import bad, check, ok, skip

NAME = "stand_only"

def script(sim):                       # what happens, in order, on the virtual clock
    sim.keep_alive()                   # a server that is there: hello now and every second
    sim.send("stand")                  # a message of the protocol: hello, stand, sit, twist, pose, stop
    sim.wait_state("standing", 15)     # run until the body is in that state (or 15 s have passed)
    sim.run_for(3)                     # sim.silence(servo), sim.stop_keep_alive() (a silent server), sim.world.faults...

@check("height", "body", "The belly is at the standing height")      # id, part, a title for people
def height(r):                         # r reads the finished run
    z = r.frames[-1][1].pose[2]
    return ok("belly at %.1f mm" % z, t=r.duration) if abs(z - 60) < 2 else bad("belly at %.1f mm" % z, t=r.duration)

CHECKS = [height]
```

A check returns `ok(detail)`, `bad(detail)` or `skip(why)`, each one line, with `t=` (seconds) for the instant it is about (the site opens the first failed check there). `r` has `timeline` (as written in `run.json`), `frames` (the floor's state every 50 ms), `ticks` (every step of the floor: time, margin to the joint limits in degrees, scrub of the loaded feet, stability margin, current), `series(name, servo=, bus=)`, `state_changes()`, `events(name)`, `injected(text)` and `world` (everything `world.py` recorded).


## The emulated body on a socket (task 2.8)

`bodyserver.py` runs the world (with the first floor under it, so the telemetry has the senses) and a WebSocket server, and answers the [body protocol](../docs/campaign/body-protocol.md) as the real body will.

```
python emu/bodyserver.py [--port 8765] [--speed 1] [--token emu] [--no-floor] [--seed 1]
```

| | |
|---|---|
| Address | `127.0.0.1` only: the class refuses any other host, and a test checks the sockets it opens. The browser's `Origin` header is refused too (a page of another site cannot command it). |
| Time | The body's clock is the virtual clock, advanced in step with the wall clock times `--speed` (1: real time). It runs as fast as the PC allows, so a large speed is only "as fast as possible": about 15 times real time with no floor, 2 times with the floor. Every message carries the body's own time (`time_us`), and a client counts in that. A message is pushed into the body at the clock of the body when it arrives. |
| Codec | Every text goes through the C codec (`body/src/codec.c`, by `bodycodec.py`) into `World.send_result`, and what the link sends comes back through it (`World.on_out`). Nothing of the protocol is written twice. |
| The rules of the connections | Decided by the C session layer of the firmware (`body/src/session.c`, called by `bodysession.py`): the roles (one commander, the others read), the token, the order (a `hello` first), the codes `no_session`, `queue_full`, `not_commander`, `bad_token`, at most four clients, who gets which message, which client is too slow. `bodyserver.py` decides none of it: it keeps the sockets, the clock, the pump and a queue of 4000 texts for each client, and does what the layer says. |
| A client that does not read | When its queue is full the layer drops the telemetry for it; the first `state` or `event` it cannot be given closes it (WebSocket 1013), and only it: the body and the other clients go on. |
| Limits of this file | A frame of at most 4096 bytes (a larger one closes the connection, 1009; between 1024 and 4096 it is `too_long`). The rest is the C body. |
| Token | The fixed word `emu` (or `--token`): it is there to test the flow, it is not a secret. The real body takes its token from its own settings. |

`bodyserver.ThreadedServer` runs it in a thread of the same process (`with ThreadedServer(speed=10, floor=False) as s: s.url`), which is what `client/tests` do; the speed there is chosen so that the seconds of the body (a stand-up takes 5) pass in a fraction of a second. A server left running for hours grows in memory (the series that the run folders use are kept): the live emulator of task 2.16 will cut them.

Tests: `tests/test_protocol_doc.py` (the examples and the tables of the contract page against the codec and the names of the body) and `client/tests/` (the protocol over the socket, and `brodyctl`).
