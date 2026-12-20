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

The body asks five things of the machine it runs on. This list is the whole border; a draft, fixed by task 2.11:

| The body asks | On the controller | In the emulator |
|---|---|---|
| send bytes on bus A or B | a serial port | the fake bus |
| which bytes have arrived on a bus | the same port | the fake bus |
| what time it is | the chip's timer | the virtual clock |
| switch the power of the servos on or off | a pin on the leg hub | the fake leg hub |
| send a protocol message, and be given the ones that arrive | a WebSocket over Wi-Fi | the scenario, or a WebSocket on the PC when the emulator runs live |

**Nothing waits.** The body and the driver never block on a read. They are given the time and the bytes that have arrived, and they answer with what to send. Two buses therefore overlap in time without threads, as they will on two serial ports of the chip, and the emulator can stop the world between any two bytes.

The C code is built as one shared library that Python loads; the five functions above are callbacks. The C tests of the core do not need Python.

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
2. **How the body rests.** The body is a rigid set of points: the eight feet and the corners of the belly. It rests on the floor on at least three of them, with the centre of mass above the triangle they make. This gives the height, the roll and the pitch, and the list of the points that touch. All the points within 1 mm of the floor count as touching (a choice: it stands for the give of plastic and gears).
3. **Where the body goes.** The feet that touched at the last step and still touch are held where they were on the floor. The body is moved and turned in the horizontal plane to keep them there as well as it can. What cannot be kept, because the legs do not agree, is the **scrub**: a length in millimetres for each foot, written in the run.
4. **Who carries what.** The weight is shared among the points that touch: the forces are vertical, they add up to the weight, they balance about the centre of mass, and none pulls downwards. Among the solutions the floor takes the most even one.
5. **What each joint feels.** The force on a foot becomes a torque on the three joints of its leg, to which the weight of the leg itself is added. The fake servos read it as load.

It reports three things as events instead of simulating them: **the body tips** (the centre of mass leaves the polygon of the points that touch), **a foot slips** (its scrub passes a threshold), **the belly touches** while the body should be standing.

What it does not know: inertia, impacts, friction, the legs pushing against each other through the floor. The robot is slow by design (a walking pace of about 10 cm/s is enough, says the proposal), which is why this floor is a fair first answer and not the last one.

## The second floor

A physics engine (MuJoCo) behind the same border: it takes the joint torques or goals from the fake servos and gives back the angles and the loads. It knows inertia, impacts and slipping, it is slower, and its model is generated from the same parameter file. Gate A is measured on it. A generated page puts the two floors side by side on the same scenarios, so that the difference is known and not guessed (task 2.6).

## Scenarios

A scenario is a small Python file with a script and its checks:

- **the script**: a list of things with a time: a protocol message from the server (`stand`, `twist`, `sit`, `stop`), a silence of the server (to trip a watchdog), a fault, a person who appears and walks along a path;
- **the checks**: functions that read the finished run and answer pass, fail or skipped, with one line of detail. They are the same checks that become rows in the table of the pull request.

Python and not a data file, because a check is a piece of logic ("the body never tipped", "it stopped within 0.5 s of the last command") and bro does the same. The first scenarios: `stand_sit`, `servo_silent`, `walk_2m`, `turn_360`, `link_lost`, `leg_fuse`, `follow_person`.

## A run

A folder named after the time, the scenario and the commit. Its format is the contract of task 2.9; this is the draft.

| File | Holds |
|---|---|
| `run.json` | `schema`; `run` (id, start, duration, commit, branch, link to CI, scenario, seed, floor, controllers); `robot` (legs, lengths, masses, a fingerprint of the parameter file); `checks` (id, part, status, detail); `timeline` (time, who, part, text); `series` (name, unit, part, points) |
| `trace.json` | at 20 frames a second: the time, the pose of the body, the position of every joint and foot in the room, which feet touch, the centre of mass, the polygon of the points that touch, the people |
| `console.log` | what the body printed |

- **The series**: the state, the command in force, the pose, the stability margin, the scrub, the force on each foot; for each servo the load, the current and the temperature; for each bus the time of an exchange and the count of failed packets; the voltage and the power.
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
- **Never colour alone.** A foot that touches is a full disc, a foot in the air is a ring. Every leg has its name (L1 to L4, R1 to R4). The legs on the far side of a vertical view are thinner. A state is always also a word.
- **Next to the views**: the state, the command in force, a bar of load and a number of temperature for each servo, the two buses with their time and their errors, the voltage and the power, the event of the moment and the list of the events.
- **The controls** are those of bro's replay: play and pause, the speeds 1x to 16x, a slider, previous and next event, the keyboard. The replay never starts by itself. Without JavaScript the page shows the first instant, drawn by the generator, and all the tables.

## The site

A generator in Python with the standard library only, started from a copy of bro's `emu/site/` (same owner, MIT license): the way it builds pages, checks links, keeps a history and tests the replay in a headless browser is kept; the drawing of the replay is new. Pages: the last run; one page for each run; the history; **the fake body**, which says what is emulated and what is not and carries the [drawing of the robot](drawing/index.html).

The site is a folder of files: it opens with a double click, because the data of a run are written inside its page and nothing is fetched.

The test of the replay does what bro's does: it opens the built pages in a headless Chrome and compares what is drawn with what the trace says, at three instants, in every view.

## CI and the replay of its runs

On every pull request and on the main branch:

1. `make check`: the C tests under the sanitizers, the Python tests, the links of the documents.
2. The scenarios run on the first floor. Each leaves its run folder.
3. The folders are validated against the contract; the site is built and its replay is tested.
4. The table of the checks is written in the summary of the job.
5. The run folders and the site are kept as artifacts for 90 days.

To look at a run of CI on the PC: `make replay RUN=<number of the CI run>`. It downloads the artifact, adds the run to a local copy of the site and opens it. `make replay-local` does the same with the last local run.

**The history.** On the main branch each run is added to a branch that holds only the site, as bro does. Whether that site is also served on the web depends on the repository being public: this is [decision 1.15](campaign/tasks.md#phase-1-the-users-decisions).

## Live

The same loop, at the speed of the clock on the wall: `make emu` starts the emulated body, which listens for the body protocol on a port of the PC, and a page with the same four views, fed by the trace as it is produced. `brodyctl --emu stand` then does to the emulator what `brodyctl stand` will do to the robot. bro's server can be pointed at it too: this is how bro's side of the work starts without a body (phase 7). A live session can be saved as a run.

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

Whether the plastic bends. How much play the gears have. How hot a real servo gets. How the Wi-Fi behaves in the house. How loud the legs are. Whether a real foot slips on a real floor. The gates B and C exist for these, and what they find goes back into the emulator's parameters.

## Choices that wait for the user

They are decisions 1.13 to 1.15 of the [plan](campaign/tasks.md#phase-1-the-users-decisions): whether this design and the drawing are accepted as written, whether the four views are the planes that were meant, and whether the repository is public from the start, which decides if the history of the runs is a site on the web.

See also: [The design](campaign/design.md) · [The plan](campaign/tasks.md) · [Hardware](hardware.md)
