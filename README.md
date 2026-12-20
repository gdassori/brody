# brody

A walking base with eight legs that carries the camera of [bro](https://github.com/gdassori/bro), a voice and video assistant on a hacked Wi-Fi camera. The camera stays the head and is not modified; brody gives it legs, 5 V and a place to sit, so that bro can come when it is called, follow its person and grow attached to them.

**Status as of 2026-12-20:** the plan is written and the design comes before the code. The first twelve decisions are answered; three more, opened by the design of the emulator, wait for the user ([phase 1 of the plan](docs/campaign/tasks.md#phase-1-the-users-decisions)). The work will start without hardware, in an [emulator](docs/emulation.md) whose runs can be replayed in the browser. There is no code of the robot yet, no hardware, and nothing has been bought.

![brody: the general arrangement, with dimensions, joints and components](docs/img/brody-drawing.svg)

*Starting values, not measured. The page with the joints, the components and the bills of materials is [`docs/drawing/index.html`](docs/drawing/index.html).*

## Start here

- **Understand the idea:** [`docs/campaign/proposal.md`](docs/campaign/proposal.md)
- **See how it is made:** [`docs/campaign/design.md`](docs/campaign/design.md)
- **See the body drawn:** [`docs/drawing/index.html`](docs/drawing/index.html), with dimensions, joints, components and bills of materials (open it in a browser)
- **See how the emulator is designed:** [`docs/emulation.md`](docs/emulation.md)
- **Talk to the body:** [`docs/campaign/body-protocol.md`](docs/campaign/body-protocol.md), the messages between the server and the body (version 1); `client/brodyctl --emu stand` drives an emulated body ([`client/`](client/README.md))
- **Know where we are:** [`docs/campaign/tasks.md`](docs/campaign/tasks.md)

## Working on it

`make check` is the one command that checks everything, here and in CI. It creates the pinned Python environment (`.venv/`, Python 3.12), then runs: the C tests of `core`, `bus` and `body` (with sanitizers), the build of the shared library `build/libbrody.so`, the guard that keeps heap and input/output out of the C libraries, the Python tests, the check that the drawing outputs are up to date, and the check that every link and anchor in the Markdown files resolves. It ends with `brody: all checks passed`.

To see the emulated body at work: `make -C emu runs` runs the scenarios (`stand_sit`, `servo_silent`) on the first floor into `build/runs/`, and `python emu/run.py --scenario stand_sit --check` runs one ([how](emu/README.md#running-a-scenario-task-212)).

The runs of CI, with their history, are published at <https://gdassori.github.io/brody/>; `make replay RUN=<n>` brings one of them to the PC ([how](docs/emulation.md#ci-and-the-replay-of-its-runs)).

## The robot in one table

Every value is the plan's choice, not a measurement. Where the user has not answered yet, the table says so. Prices, masses and electrical numbers are in [`docs/hardware.md`](docs/hardware.md).

| | |
|---|---|
| Legs | Eight, with three joints each ([decision 1.1](docs/campaign/tasks.md#phase-1-the-users-decisions)) |
| Servos | 24 smart serial servos that report position, load, temperature and voltage; the recommended one is the Feetech STS3215, 12 V variant ([decision 1.2](docs/campaign/tasks.md#phase-1-the-users-decisions)) |
| Controller | One ESP32-S3 on the robot, with the servos on two serial buses |
| Head | bro's camera, not modified, on an adapter plate, powered at 5 V by the body |
| Where the gait runs | On the controller, in a C core that the emulator shares ([decision 1.3](docs/campaign/tasks.md#phase-1-the-users-decisions)) |
| Normal state at rest | Lying on its belly with the motors off; it stands up only to move |
| Link to the server | The server connects to the controller over Wi-Fi: JSON over a WebSocket, with a velocity valid for half a second |
| The bond | A number for each person that grows with the time spent together and fades slowly with absence; it decides how much brody looks at them, greets them, follows them and stays close ([design](docs/campaign/design.md#the-bond)) |

## Map

| Page | What it contains |
|---|---|
| [The idea](docs/campaign/proposal.md) | Goal, what "sensible" means here, non-goals. |
| [The design](docs/campaign/design.md) | The bond, the decisions and what was rejected, the robot in numbers, the seams, the body protocol, the gates, measurable goals, safety, risks, checks against the sources. |
| [The body protocol](docs/campaign/body-protocol.md) | The contract between the server and the body: the messages, their units, the states, the timing, the errors and how a new version is made. |
| [The plan](docs/campaign/tasks.md) | The phases and tasks, each with a done-check, and the decisions of the user. |
| [Emulation](docs/emulation.md) | The design of the emulator: what is real and what is fake, the clock, the fake servos, the two floors, a run, the views, the replay of the runs of CI. |
| [The drawing](docs/drawing/index.html) | The robot in three views with dimensions, the 24 joints, the components, power and data, the bill of materials, the software and its licenses. Generated from [`params/robot.toml`](params/robot.toml). |
| [Hardware](docs/hardware.md) | The parts with their sources, the mass budget, the budget and the three purchases. |
| [The story of the idea](project.md) | The chat where the idea was born, and what the check corrected. |

## brody and bro

- **bro owns the head:** microphone, speaker, video, pan/tilt, speech, vision and the brain. It also owns the list of spoken commands, the rule for listening while the body moves, and knowing who is who.
- **brody owns the body:** legs, gaits, standing up and sitting down, the reflexes that keep it safe, and the body protocol with its client. It also owns the heart: the bond with each person and what brody wishes to do about it.
- **The seams:** the body protocol over Wi-Fi, the head mount, spoken commands, following a person, who is who, the heart and the `moving` flag. They are listed in the [design](docs/campaign/design.md#the-seams).
- **Nothing depends on the other for its own work:** the body is built and tested before the camera is flashed, and bro without the body stays what it is.

## License

MIT: see [LICENSE](LICENSE). It is [decision 1.9 of the plan](docs/campaign/tasks.md#phase-1-the-users-decisions).
