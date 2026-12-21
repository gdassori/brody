[brody](../README.md) › Emulation

# The emulator: design

**Status as of 2026-12-20:** a design. No line of it is written yet: the user asked for the design before the code ("prima di fare il codice facciamo il design"). Every number on this page is a choice or an estimate, and says which.

The emulator is the place where brody is built before its hardware exists, and where it is debugged after. The user asked for it in these words: "un emulatore su cui lavorare, con rendering 2d in diversi piani di prospettiva e replay run da CI tipo 'bro'". The pattern is the one of [bro's emulation](https://github.com/gdassori/bro/blob/main/docs/emulation.md): a fake world around the real code, a written format for a run, a static site that replays it. The overview and the reasons are in the [design of the campaign](campaign/design.md#the-emulator); the tasks are 2.9 to 2.16 of the [plan](campaign/tasks.md#phase-2-core-and-emulator-no-hardware-no-money).

## In short

1. **The code of the robot is real, the robot is fake.** The core, the bus driver and the protocol are the C files that will run on the controller, built for the PC. Servos, buses, floor, server and people are fakes written in Python.
2. **One clock, and it is not the clock on the wall.** Time advances only when the emulator says so. A run of five minutes takes seconds, and the same seed gives the same bytes.
3. **A run is a folder.** `run.json` says what happened and whether the checks passed; `trace.json` says where every joint was, twenty times a second.
4. **The site draws the folder.** Four flat views, one clock, the numbers next to the picture. No 3D engine, no server, no request to the outside.
5. **CI keeps the runs.** A run that failed on a pull request is downloaded with one command and replayed on the PC.

## The pieces

```mermaid
flowchart LR
  subgraph real["Real code, built for the PC"]
    BODY["body: control loop,<br/>protocol, watchdogs"]
    CORE["core: kinematics,<br/>gaits, states, safety"]
    BUS["bus: driver of<br/>the servo bus"]
    BODY --> CORE
    BODY --> BUS
  end
  subgraph fake["Fakes, in Python"]
    SCN["scenario: server,<br/>people, faults"]
    WIRE["two fake buses"]
    SRV["24 fake servos"]
    FLOOR["floor"]
    CLOCK["virtual clock"]
  end
  SCN -- "protocol messages" --> BODY
  BUS -- "bytes" --> WIRE --> SRV
  SRV -- "joint angles" --> FLOOR
  FLOOR -- "load on each joint" --> SRV
  CLOCK -.-> BODY
  CLOCK -.-> SRV
  BODY --> RUN["run folder"]
  FLOOR --> RUN
  SRV --> RUN
  RUN --> SITE["site: views and replay"]
```

| Piece | Folder | Language | On the robot it is |
|---|---|---|---|
| core | `core/` | portable C, no input and no output | the same files |
| bus | `bus/` | portable C | the same file |
| body | `body/` | portable C | the same files, with the controller's serial ports, Wi-Fi and pins behind them |
| fake servos, buses, floor, clock, scenarios | `emu/` | Python | the real things |
| site | `emu/site/` | Python, standard library only, and a little JavaScript for the replay | the same site, fed by the logs of the real robot |

`body/` is new in the plan. It is the program of the robot without the machine under it: the loop that every 20 ms reads the servos, steps the core and writes the servos, the handling of the protocol messages, the watchdogs. The firmware is then only the thin layer that gives it serial ports, Wi-Fi and pins, and the emulator is another thin layer that gives it fakes.

## The line between real and fake

The body asks five things of the machine it runs on, and may ask a sixth, the senses (task 2.18). This list is the whole border; a draft, fixed by task 2.11:

| The body asks | On the controller | In the emulator |
|---|---|---|
| send bytes on bus A or B | a serial port | the fake bus |
| which bytes have arrived on a bus | the same port | the fake bus |
| what time it is | the chip's timer | the virtual clock |
| switch the power of the servos on or off | a pin on the leg hub | the fake leg hub |
| send a protocol message, and be given the ones that arrive | a WebSocket over Wi-Fi ([the contract](campaign/body-protocol.md)) | the scenario, or a WebSocket on 127.0.0.1 (`emu/bodyserver.py`, task 2.8: the sockets and the clock are Python, the rules of the connections are the firmware's own C layer, `body/src/session.c`) |
| optional: the latest readings of the senses (the pressure of the eight feet, the attitude) and their age | the converters of the feet and the inertial sensor | the fake senses, fed by the floor (below) |

**Nothing waits.** The body and the driver never block on a read. They are given the time and the bytes that have arrived, and they answer with what to send. Two buses therefore overlap in time without threads, as they will on two serial ports of the chip, and the emulator can stop the world between any two bytes.

The C code is built as one shared library that Python loads; the functions above are callbacks. The C tests of the core do not need Python.

## One clock

The clock is a number of microseconds that only the emulator moves. Three things happen on it: a byte arrives (10 µs after it was sent, at 1 Mbit/s), the servos and the floor take a step (every 1 ms and every 5 ms: choices), the body's control loop ticks (every 20 ms, from the [design](campaign/design.md#time-on-the-bus)). Because no code reads the clock on the wall, a run does not depend on how fast the PC is, and a failure seen in CI happens again on the PC at the same microsecond.

The live emulator ([below](#live)) is the same loop, slowed down to the clock on the wall.

## The fake servo

A fake servo is a memory table and a small motor.

- **The table** has the registers of the real one at the same addresses ([hardware](hardware.md#registers)): number, limits, torque enable, acceleration, goal position, time and speed, and the present position, speed, load, voltage, temperature and current.
- **The packets** are the real ones, byte for byte: ping, read, write, the write to many servos at once and the read of many at once, with the checksum. A wrong checksum is ignored, as the real servo does. The check is the maker's own Python library, unchanged, talking to the fakes (task 2.10).
- **The motor** moves the position towards the goal inside the limits of speed and acceleration. The torque that the floor asks of the joint becomes the load and the current. When the floor asks more than the servo can give, the joint yields, the load saturates, and after a time the protection trips, as on the real servo.
- **Heat** is one number per servo that rises with the square of the current and falls towards the room. Its two constants are not in the sources: they are estimates until gate B measures a real leg, and until then the temperature in a run is good for comparing two gaits, not for saying how hot a servo gets.
- **Voltage** is that of the battery minus what the current of all the servos takes away.

**Faults** are scripted by the scenario: a servo that stops answering, a leg whose fuse has blown (three servos silent at once), a noisy line (bytes damaged at a given rate), a battery that runs low, a servo that reaches its temperature limit.

What the sources do not give is a parameter with the word "estimate" next to it: the time a servo waits before it answers (0.3 ms in the design), the thermal constants, the play of the gears, the time before the protection trips.

## The fake bus

One wire for each bus: every byte that is sent is heard by everybody, the sender included, as on the real half-duplex line. If two speak at once the bytes are damaged. Each byte takes 10 µs; a servo answers after its waiting time. The emulator measures how long each exchange takes on the virtual clock and writes it in the run: this is the first check of the claim that [one controller is enough](campaign/design.md#d1-one-controller).

## The first floor

The floor that runs on every change. It is quasi-static: it finds the pose in which the body rests, and never integrates a force over time. Two hundred times a second of emulated time it does this:

1. **Where the feet are.** From the angles of the 24 fake servos and the lengths of the parameter file it computes every joint and every foot in the frame of the body. This kinematics is written apart from the one in the core, on purpose: one is the robot's idea of itself, the other is the world. A test compares the two.
2. **How the body rests.** Every point that may touch (the eight feet and the corners of the belly) is a **spring that only pushes**: its force is its stiffness times how far the point would be below the ground under it, and zero if it is above. A foot is a rubber bulb, a leg and its gears: an eighth of the weight squashes it by `feet.squash` of the parameter file (1 mm, the bulb of `mech/dims.toml`; the play of the leg is not in it, nobody measured it, gate B on the test leg will). A belly corner is a stiff plate, 20 times a foot. The body rests where the forces of the springs balance the weight and its moment about the centre of mass: this is the lowest point of the energy of the springs plus the potential of the weight, found by Newton's method (at most 40 rounds, a step is taken only if the energy goes down, no random start: the same inputs give the same bytes). This gives the height, the roll and the pitch, the force on every point, and which points carry (a force over 2 % of the weight: about what the pressure of a foot can show). A foot commanded 1.5 mm short of the others still carries, less; one 5 mm short carries nothing. When no pose of rest exists near the one before (the centre of mass is outside what can carry it) the body tips onto the nearest resting pose of the rigid points, and the springs find the pose from there.
3. **Where the body goes.** The feet that touched at the last step and still touch are held where they were on the floor. The body is moved and turned in the horizontal plane to keep them there as well as it can. What cannot be kept, because the legs do not agree, is the **scrub**: a length in millimetres for each foot, written in the run.
4. **Who carries what.** The forces of the springs of step 2, vertical, add up to the weight and balance about the centre of mass: nothing of the sharing is chosen, it follows from the stiffness of the points and their heights. A body that stands on more than three points has one answer, which is what a rigid body cannot give.
5. **What each joint feels.** The force on a foot becomes a torque on the three joints of its leg, to which the weight of the leg itself is added. The fake servos read it as load.

It reports three things as events instead of simulating them: **the body tips** (the centre of mass leaves the polygon of the points that carry, and the body goes to another pose of rest), **a foot slips** (its scrub passes a threshold), **the belly touches** while the body should be standing.

What it does not know: inertia, impacts, friction, the legs pushing against each other through the floor. It knows the give of a foot, but only as one number for all feet (a spring that is the same at every load: a bulb gets stiffer as it squashes, and the play of a gear is not a spring), and it does not know the give of the belly beyond a stiff plate. The trace draws a foot that touches on the ground, not under it: the give is in the pose of the body and the forces, not in the drawing. The give matters where the rigid body hid it: on uneven ground a rigid body rests on three feet and the others hang, and a foot that is a millimetre short carries nothing; here it carries less, and the body leans. The robot is slow by design (a walking pace of about 10 cm/s is enough, says the proposal), which is why this floor is a fair first answer and not the last one.

**A ramp, and a hand.** Two things the environment can do to this floor, for the balance of the body (task 2.19). The floor can be a **ramp**: a plane inclined by an angle about an axis in the horizontal plane. The frame of the run stays the plane of the floor, so the site, the run format and the views need no change; the scenario writes an event of the environment ("the floor is a ramp of 10 degrees") and the pose of the body in the run is still the pose against the floor. Gravity is what is tilted in that frame: the feet carry the weight times the cosine of the angle, the centre of mass is judged where it falls along gravity on the plane (downhill of where it stands), the rest of the weight is taken by the feet along the plane, and the inertial sensor reads the attitude against true vertical, so on a ramp it reads the ramp. **What the first floor does not do on a ramp:** there is no friction limit, so a foot never slides down whatever the angle (the slip event is only the scrub of a held foot); nothing falls, rolls or sways while the body turns, so the levelling is shown without the dynamics it will meet on the second floor; the ramp is one plane (the pieces of ground are task 2.20); and the views do not draw it. The environment can also **turn the body over by hand**: the pose is forced (a roll and a pitch, clear of the floor), the feet carry nothing and the joints feel nothing, until it puts the body back as it was. The scenario `tipped` uses it to show the turned-over fault: it shows what the body does when its sensor says it is upside down, not a fall, which this floor cannot make.

**Uneven ground (task 2.20).** The floor can have a **ground of pieces** (`floor.set_ground`, `Sim(ground=...)`, or `GROUND` in a scenario; the pieces are in `ground.py`): a sill (a bar across the path), a step up or down, a ramp that starts at a line, a carpet that gives under load. `ground.height(x, y)` says how high the rigid ground is and `ground.kind(x, y)` whether it is `rigid` or `soft`; the pieces are bands across the path (they have no extent along y) and their heights add. With no piece the floor is flat and runs the same code with the ground at zero. With pieces, each of the twelve points (eight feet, four corners of the belly) rests on the height of the ground under it instead of zero: each point is a spring against the height of the ground under it, with the same pose of rest as on the flat floor (one code path), and the rest of the five steps follows with the height under each point (the touch, the held feet, the forces, the torques, the margin, the scrub). Where a point is in plan depends on the pose it rests in, so the height under it is found by a few rounds (at most 8, until nothing changes by 1 micrometre); a carpet is a second spring in series with the foot, up to its limit (it gives the depth of the force over its stiffness, then it is a rigid ground), and where a carpet lies is part of the rounds. The fake senses need nothing new: the pressure of a foot is its force, and the attitude is the pose. The ground and the global ramp do not go together, and a hand that holds the body ignores the ground. What the floor reports, as events with a count and not as what the body senses: **a foot touches early** (it meets the ground more than 3 mm above the depth the gait puts it down at, the height of the ground in the event), **a foot hits a side face** (the path of a foot in the air crosses a vertical face below its top), **a foot finds nothing** (it is at the depth of its stance, 1 mm, and the ground is more than 2 mm under it), **the body tilts beyond 5 degrees**, **the centre of mass leaves the support**, besides the tip and the slip it always had; the early touch and the finds-nothing are not raised while the body lies on its belly (the stand-up and the sit), where the feet are not where the gait puts them. What it still does not know: **impacts** (a foot that hits a face is not stopped, bounced or hurt: the floor lifts it to the top of the ground where it ends, and the event is only a count), **friction** (a foot never slides down a slope or off an edge: it slips only by the scrub), a foot stopped by a face, a leg or the belly edge that scrapes a sill (only the feet and the four corners are points that touch), a carpet that damps or drags, and a ground with an extent along y. Scenarios: `sill_15`, `step_20`, `ramp_10`, walked with the gait as it is; they count what goes wrong and mark as known to fail the checks that the reflexes of task 2.21 are meant to make pass (`emu/README.md`).

**What this floor says of a ground of pieces, and what it cannot (finding F25).** On a ground of pieces the first floor rests a rigid body on three points: the legs, the servos and the bulbs have no give, so the other feet hang in the air until the body rocks onto them. The counts of the feet that find nothing and of the tips, and the margins near zero, are therefore an **upper bound**: a real body, which gives a few millimetres, would rock less. The reflexes of task 2.21 are judged against this baseline on this floor, and only as better or worse than it; the second floor (task 2.6) has the give, and gate A is measured there. The replay draws the ground ([the views](#the-views)): a run of a ground has the member `ground` in its [run](campaign/run-json.md#the-ground), and the site reads it from there.

## The fake senses

The body feels the floor through eight pressure sensors, one for each foot (a rubber bulb, a hose, a sensor on the body), and knows its attitude from an inertial sensor ([D13](campaign/design.md#d13-the-senses-are-in-the-software-before-they-are-in-the-hardware)). In the emulator both are fed by the floor, at their own rates on the virtual clock, behind the optional sixth function of the border.

- **The pressure of a foot** is the vertical force the floor gives it, less the share that the rubber wall carries (an estimate, 20 %), over the area of the bulb that touches (an estimate, 4 cm²), cut at the 40 kPa of the sensor. Each sensor adds a reading of its own with no load, a slow drift and noise, and the converter turns it into counts at 40 samples a second, the eight together. The fault "a hose leaks" pulls one foot's pressure to zero with a time constant of 0.5 s, whatever the load.
- **The attitude** is the true roll, pitch and yaw of the floor with a bias and noise (the yaw also drifts), the turn rates and the direction of gravity, 100 samples a second.
- The noise has a random stream of its own, seeded from the seed of the run: nothing else in a run changes.

**What a run records of them** ([the contract](campaign/run-json.md#the-senses)). At every step of the floor (5 ms) the emulator keeps the touch of the floor, the touch the body senses, which sensors it trusts and the attitude it senses; every 50 ms the eight pressures, the centre of pressure as sensed and as the floor has it (in the body frame), and the touch and trust for the trace. So every scenario has the senses in its run, the timeline says when a sensor stops being trusted and when it is trusted again, and the site draws the sensed touch beside each foot.

**What the checks on them mean.** They compare the body with the floor, they do not judge the sensor (which is fake):

- `touch-sensed` (in `walk_2m`): between the first standing and the end of the walk, every touchdown and lift-off of the floor has a change of the same kind of the sensed touch within 50 ms, and every sensed change has one of the floor near it. A change of the floor undone within 25 ms (the foot grazes the floor) is not one: the sensor samples every 25 ms. Standing up and sitting down are not judged: the floor then calls "touch" a foot that bears nothing.
- `cop-sensed`: the centre of pressure as sensed is within 15 mm of the one of the floor while the body stands on all eight feet, and within 30 mm while it walks (frames where the floor carries all the weight), and it is valid in at least 95 % of the frames of the walk.
- `attitude-sensed`: roll and pitch as sensed are within 1 degree of the floor's, from 0.1 s on.
- `hose_leak` (a scenario: the hose of one foot leaks from the touchdown of that foot, 3 s into the walk): the sensor is reported as not trusted within 1 s (`leak-found`: the body finds it by the steady fall of the pressure while the servos carry, in about 0.4 s; a leak that begins in a swing or in the last 0.3 s of a stance is only seen at the next touchdown, the old rule of a second of stance in all); from then on the touch of that foot is the load of its servos at every step (`touch-from-servos`); the other seven are never doubted (`others-trusted`); the body raises no fault; the walk reaches 1 m.

What these are not. They have no temperature (a real bridge sensor drifts with it, and the zero taken at every swing is what hides that, not a model of it). There is no dynamics of the hose: no volume, no delay, no creep of the rubber; the pressure follows the force of the floor at once, so the touch seen by the body is faster than a real hose will give. The floor is quasi-static: it has no impact, so the pressure has no peak at a touchdown, and the inertial sensor sees the accelerations of a slow body, not of a step. The areas and shares are estimates until the test leg (gate B). The body takes the zero and the touch from these readings as it will from the real ones; what is measured here is the logic, not the sensor.

## The second floor

A physics engine (MuJoCo) behind the same border: it takes the joint torques or goals from the fake servos and gives back the angles and the loads. It knows inertia, impacts and slipping, it is slower, and its model is generated from the same parameter file. Gate A is measured on it. A generated page puts the two floors side by side on the same scenarios, so that the difference is known and not guessed (task 2.6).

## Scenarios

A scenario is a small Python file with a script and its checks:

- **the script**: a list of things with a time: a protocol message from the server (`stand`, `twist`, `sit`, `stop`), a silence of the server (to trip a watchdog), a fault, a person who appears and walks along a path;
- **the checks**: functions that read the finished run and answer pass, fail or skipped, with one line of detail. They are the same checks that become rows in the table of the pull request.

Python and not a data file, because a check is a piece of logic ("the body never tipped", "it stopped within 0.5 s of the last command") and bro does the same. The scenarios there are today, as `SCENARIOS` in `emu/Makefile` lists them: `stand_sit`, `servo_silent`, `leg_stuck`, `walk_2m`, `turn_360`, `slope_10`, `tipped`, `hose_leak`, `sill_15`, `step_20`, `ramp_10`. Others that were planned (a lost link, a blown fuse, following a person) are not written yet.

## A run

A folder named after the time, the scenario and the commit. Its format is the contract of task 2.9; this is the draft.

| File | Holds |
|---|---|
| `run.json` | `schema`; `run` (id, start, duration, commit, branch, link to CI, scenario, seed, floor, controllers); `robot` (legs, lengths, masses, a fingerprint of the parameter file); `checks` (id, part, status, detail); `timeline` (time, who, part, text); `series` (name, unit, part, points) |
| `trace.json` | at 20 frames a second: the time, the pose of the body, the position of every joint and foot in the room, which feet touch, the centre of mass, the polygon of the points that touch, the people |
| `console.log` | what the body printed |

- **The series**: the state, the command in force, the pose, the stability margin, the scrub, the force on each foot; the senses (pressure of each foot, centre of pressure as sensed and of the floor, roll and pitch as sensed); for each servo the load, the current and the temperature; for each bus the time of an exchange and the count of failed packets; the voltage and the power.
- **Positions, not angles, in the trace.** The site then only projects points onto planes: it has no kinematics of its own that could disagree with the emulator's. Lengths are whole tenths of a millimetre; a minute of walking is under one megabyte (an estimate from the count of the numbers).
- **What is not the same at every run** (the start time, the link to CI) lives only under `run`. Everything else must come out identical from the same commit and seed, and a check compares it.

The log of the real robot will be written in the same format (phase 5), so that a real walk is replayed by the same site, next to the emulated one.

## The views

![The four views of the replay, as a sketch](img/emulator-views.svg)

*A sketch of the layout with one invented pose. Not a run.*

The frame is the usual one for robots: x forward, y to the left, z up, in millimetres.

| View | Plane | Shows best |
|---|---|---|
| From above | the floor | which feet touch, the polygon they make and the centre of mass inside it, the path walked, the heading, the person and the circle of 0.8 m |
| From the side | vertical, along the heading | the height of the body, the lift and the length of a step, the pitch |
| From the front | vertical, across the heading | the width of the stance, the roll, a leg that sags |
| Oblique | tilted | the whole body at a glance |

- **The vertical planes turn with the heading and with nothing else.** A body that turns is still seen from its side; a body that leans is seen leaning.
- **The view from above can follow the body or stay with the room.** Following is the default; staying shows the path.
- **The ground, for a run that has one** (the first floor of task 2.20: a sill, a step, a ramp, a carpet). The views draw it from `ground.pieces` of the run (the trace does not hold it) and a run without a ground is drawn as before. *From the side and from the front* the flat floor line is the **profile of the ground under the vertical plane through the body**: a sill is a bump, a step a step, a ramp a slope, a carpet a line with short strokes under it (soft). The plane is cut along the heading and across it, and the ground is fixed to the room, so after a turn the cut line is no longer along x; a foot is a little in front of, behind or beside that plane, so each foot that touches also has a short tick at the height of the ground under *it*, and a foot sits on its tick in every instant. *From above*: a band for each piece with its name ("sill 15 mm", "step +20 mm", "ramp 10°", "carpet"), a thick line at each face. *Oblique*: the grid lies on the ground and the faces are shaded, so that the heights read. A legend says what is drawn. The events of the ground (a foot that touches early, hits a side face or finds nothing, the body that tilts, the centre of mass that leaves the support) have a triangle and the word *ground* in the list, a triangle on a time line of the events, and the triangle in the event of the moment, so that they read without colour. A command in the events is written as the sentence of the command in force, as in the line of the command.
- **Never colour alone.** A foot that touches is a full disc, a foot in the air is a ring. Every leg has its name (L1 to L4, R1 to R4). The legs on the far side of a vertical view are thinner. A state is always also a word.
- **Next to the views**: the state, the command in force, a bar of load and a number of temperature for each servo, the two buses with their time and their errors, the voltage and the power, the event of the moment and the list of the events.
- **The controls** are those of bro's replay: play and pause, the speeds 1x to 16x, a slider, previous and next event, the keyboard. The replay never starts by itself. Without JavaScript the page shows the first instant, drawn by the generator, and all the tables.

## The site

A generator in Python with the standard library only, started from a copy of bro's `emu/site/` (same owner, MIT license): the way it builds pages, checks links, keeps a history and tests the replay in a headless browser is kept; the drawing of the replay is new. Pages: the last run; one page for each run; the history; **the fake body**, which says what is emulated and what is not and carries the [drawing of the robot](drawing/index.html).

The site is a folder of files: it opens with a double click, because the data of a run are written inside its page and nothing is fetched.

The test of the replay does what bro's does: it opens the built pages in a headless Chrome and compares what is drawn with what the trace says, at three instants, in every view.

## CI and the replay of its runs

Two workflows. `check.yml` runs `make check` (the C tests under the sanitizers, the Python tests, the links of the documents). `emu.yml` runs on every pull request and on the main branch, and by hand (`workflow_dispatch`):

1. The job `runs` builds the shared library and runs every scenario of the list in `emu/Makefile` (`make -C emu ci-runs`), each into its own run folder. Every scenario runs even if an earlier one failed; the step is red if a check failed. The id of a run is `ci-<run id>-<attempt>-<scenario>`, and `run.url` is `https://github.com/gdassori/brody/actions/runs/<run id>` (the options `--id` and `--url` of `emu/run.py`; the commit and branch of a pull request are those of its head, not of the temporary merge).
2. Every folder is validated against the contract (`emu/check-run-json.py`).
3. The table of the checks, one per scenario with the status and the detail of each check, is written to the summary of the job (`emu/run-summary.py`).
4. A site is built from these runs alone, with no fixture run, and checked (`check-site.py`, and `test-replay.py` in the Chrome of the runner, which is required: a runner without it fails the job).
5. Two artifacts are kept for 90 days, also when the job is red: `brody-runs` (the run folders) and `brody-site` (the built site).

To look at a run of CI on the PC: `make replay RUN=<n>`, where `<n>` is the number in the address of the run, `https://github.com/gdassori/brody/actions/runs/<n>` (not the small number of the list). It downloads the artifact `brody-runs` with `gh run download` (so `gh` must be installed and logged in), builds a site from those runs under `build/replay/<n>/site`, checks it, prints the path of its `index.html` and opens it if `xdg-open` and a display exist (it exits 0 without them). `make replay-local` does the same with the last local runs in `build/runs` (it runs the scenarios first if there are none) and touches no network.

**The history, on GitHub Pages.** The job `publish` runs after `runs`, also when `runs` is red (a red run belongs in the history) but not when the workflow was cancelled. It clones the branch `gh-pages` (if it does not exist or holds only `.nojekyll`, the history starts empty), adds the runs of this workflow run with the generator of this commit, drops the runs beyond the newest 100 of each scenario, builds again and checks the result (`check-site.py`, and the replay in Chrome on a sample: the newest two runs of each scenario and the oldest, so that the time does not grow with the history). The logic is in `emu/site/publish.py`, which runs without GitHub and is tested against a local bare repository (`emu/tests/test_publish.py`).

- **On the main branch** (push or `workflow_dispatch`) it makes one commit as `github-actions[bot]` and one normal push to `gh-pages`, retried from the new tip if the branch moved (never a force push). Then it asks GitHub for a Pages build (`POST /repos/{repo}/pages/builds`), because a push made with the token of a workflow does not start one; if Pages is not enabled the job fails with a message that says so. Publications on main wait for each other and are never cancelled.
- **On a pull request, or any ref but main, it is a dry run:** the runs are added to a clone, the site is built and checked, and nothing is committed or pushed. It shows that the publication would work, with the generator of the branch.
- A run id that is already on the site with other content (a re-run of the same workflow run) is skipped with a warning: a run is never changed.

The published site, with the history of the runs of the main branch, is at <https://gdassori.github.io/brody/>. It holds real runs only, no fixture run.

## Live

The same loop, at the speed of the clock on the wall: `make emu` starts the emulated body, which listens for the body protocol on a port of the PC, and a page with the same four views, fed by the trace as it is produced. The body protocol itself, and an emulated body that answers it on a socket, are [task 2.8](campaign/tasks.md) (the [contract](campaign/body-protocol.md), `emu/bodyserver.py`); this section is what the live page adds. `brodyctl --emu stand` then does to the emulator what `brodyctl stand` will do to the robot. bro's server can be pointed at it too: this is how bro's side of the work starts without a body (phase 7). A live session can be saved as a run.

The drawing code is one: the replay reads a finished trace, the live page reads the same frames as they arrive.

## More than one controller

The user allows two or more controllers if they are needed ("se necessario usiamo anche 2 o piu' ESP32"). The emulator is how the need is found before anything is soldered:

- the time of the buses is counted byte by byte on the virtual clock, for one controller with two buses;
- the body is written from the start as two halves with a narrow border between them: the **legs** (the control loop, the buses, the core) and the **link** (the protocol, the watchdogs, later the sensors). On one controller the border is a function call. On two it is a serial line, and the emulator can put a fake line with its delay there and run the same scenarios.

What the emulator on the PC cannot count is the time of the processor. That is measured on a real chip (task 5.2), or in QEMU if the check of task 2.15 says that it can be done.

## What comes from bro

| From bro | Here |
|---|---|
| A run is a folder with a written format | the same, with a trace of positions added |
| The site: generator, history, check of the links, test in a headless browser | copied as the starting point |
| The replay: one clock, the controls, no start by itself, readable without JavaScript | the same rules; the drawing is new |
| The camera's firmware runs in QEMU | here the code built for the PC comes first; QEMU for the controller is a later task with a check of the sources in front (2.15) |
| The plan with done-checks and evidence | the same |

## What the emulator cannot tell

Whether the plastic bends. How much play the gears have. How hot a real servo gets. How the Wi-Fi behaves in the house. How loud the legs are. Whether a real foot slips on a real floor. The gates B and C exist for these, and what they find goes back into the emulator's parameters. Nor does it tell whether the code runs on the chip: that the three libraries compile for the ESP32-S3, use no double arithmetic and fit is shown by `make esp32` (see [firmware](../firmware/README.md#the-libraries-for-the-chip-make-esp32)); the time of a control cycle on the chip is shown by nothing yet.

## Choices that wait for the user

They are decisions 1.13 to 1.15 of the [plan](campaign/tasks.md#phase-1-the-users-decisions): whether this design and the drawing are accepted as written, whether the four views are the planes that were meant, and whether the repository is public from the start, which decides if the history of the runs is a site on the web.

See also: [The design](campaign/design.md) · [The plan](campaign/tasks.md) · [Hardware](hardware.md)
