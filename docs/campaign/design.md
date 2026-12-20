[brody](../../README.md) › Campaign › Design · [Proposal](proposal.md) · [Plan](tasks.md)

# The design

brody is a walking base with eight legs that carries [bro](https://github.com/gdassori/bro)'s camera. This page says how it is made, which choices were taken and which were rejected, and what measurement stands behind each claim. Where a number is an estimate and not a measurement, it says so, and it names the task that will measure it.

## In seven lines

1. **Eight legs, three smart servos each.** The servos sit on a serial bus and report position, load, temperature and voltage.
2. **One microcontroller on the robot**, an ESP32-S3, runs the legs: it turns "go forward at 5 cm/s" into 24 joint angles, fifty times a second.
3. **The home server says where to go**, over Wi-Fi. It never says how to move a leg.
4. **bro's camera is the head.** It is not modified. The body gives it a plate to sit on and 5 V.
5. **At rest the robot lies on its belly with the motors off.** It is silent and it uses almost nothing. It stands up only to move.
6. **The same code runs in the emulator, on the bench and on the robot.** The emulator comes first: the work starts there, without hardware, every run can be replayed in the browser, and its numbers decide what is bought.
7. **brody attaches to one person.** A bond that grows with the time spent together decides how much it looks at them, greets them, follows them and stays close.

## What is kept and what is dropped

The first idea is the chat summarised in [the story of the idea](../../project.md). This is what happened to each part of it.

| In the chat | In brody | Why |
|---|---|---|
| A spider with eight legs and 24 joints | **Kept** | It is what the user wants. [Gate A](#the-gates) confirms in simulation that the servos can carry it. |
| Smart serial servos with feedback | **Kept** | They give position, load and temperature for each joint without any other sensor. |
| bro's camera as the head | **Kept** | It is the reason for the project. |
| Parts designed as code and printed in 3D | **Kept** | The design can be checked by a command: size, mass, collisions. |
| 32 ESP32-S3, one for each servo | **One ESP32-S3** | Each servo already has its own position loop inside, and all of them share one bus. One controller writes all the targets and reads all the answers in a few milliseconds ([D1](#d1-one-controller)). |
| A "fault-tolerant" bus with a resistor on every pin | **A fuse for each leg, and two buses** | A resistor protects a pin from burning, not the bus from stopping: a chip stuck low against one that drives high leaves the line at half voltage, which is no logic level at all ([D4](#d4-faults-are-contained-by-fuses-and-by-two-buses)). |
| A custom octagonal board, four layers, thick copper | **No custom board** | The thick copper was there to feed 32 chips. Without them, bought parts and one hand-wired board are enough ([D5](#d5-no-custom-board)). |
| Six scanner sensors, each with its ESP32 | **A place and a connector for a payload** | A scanner is another project. The body must first walk. |
| An inertial sensor on its own ESP32 | **One sensor on the same controller** | It is one chip on two wires. |
| A LiPo pack that feeds the servos directly | **A protected Li-ion pack, checked against the servo's voltage** | The robot lives in a home; and a full 3S pack is at 12.6 V, which only one variant of the servo accepts ([D10](#d10-power)). |
| 1,125 € in the estimate that the user accepted, about 1,150 € in the last summary | **About 1,110 €, at the ceiling** ([hardware page](../hardware.md#budget)) | The chat counted a servo at about 20 €; a shop in the EU sells it at 27.78 €. The board that was removed pays for the difference, and no more than that. |

## The user's words

Dated, in the user's words, as in bro.

- 2026-12-20, in the chat: "bella l'idea dell'anello ma non e' fault tolerant". Tolerance to faults matters to the user; it is answered in [D4](#d4-faults-are-contained-by-fuses-and-by-two-buses).
- 2026-12-20, in the chat: the user is taken by the idea of a spider robot with 24 motors, then "uno scanner ragno". Eight legs and 24 servos are the starting point ([decision 1.1](tasks.md#phase-1-the-users-decisions)); the scanner is parked as a payload.
- 2026-12-20, in the chat: "no. 1125 euro va bene. e possiamo mettere in testa al ragno una camera come github.com/gdassori/bro". 1,125 € is taken as the ceiling of the budget, and bro's camera is the head.
- 2026-12-20, to the session: "ok, fai un progetto sensato per brody: bro-s body". This plan is the answer.
- 2026-12-20, to the session, while the plan was being written: "brody deve sviluppare affetto, seguirmi". Following one person and growing attached to them became goals of the proposal, [The bond](#the-bond) below, decisions 1.11 and 1.12 and phase 8 of the plan.
- 2026-12-20, to the session, in answer to the twelve decisions of phase 1 listed with their recommended answers: "ok, aggiungiamo un emulatore su cui lavorare, con rendering 2d in diversi piani di prospettiva e replay run da CI tipo 'bro'". The "ok" is read as the recommended answer to each of the twelve decisions; two questions inside them stay open (which printer, 1.5; the quiet hours, 1.12). The rest of the sentence became [The emulator](#the-emulator), [D12](#d12-the-emulator-comes-first) and tasks 2.9 to 2.16.
- 2026-12-20, to the session: "voglio che iniziamo a lavorare anche senza hardware". Phases 2 and 3 start now. What could have waited for the hardware and does not need it (the bus driver, the protections, the firmware) is developed in the emulator first.
- 2026-12-20, to the session: "se necessario usiamo anche 2 o piu' ESP32". One controller stays the starting point; a second one is added when a measurement asks for it, and the emulator can run more than one ([D1](#d1-one-controller)).
- 2026-12-20, to the session, when the first code was about to start: "prima di fare il codice facciamo il design". No code task starts before the design of the emulator ([emulation page](../emulation.md)) and the drawing of the robot have been read by the user ([decision 1.13](tasks.md#phase-1-the-users-decisions)).
- 2026-12-20, to the session: "voglio un bell'SVG in page con dimensioni, highlight giunture, componenti, SBOM, etc.". It became the [drawing page](../drawing/index.html) (task 2.17): the robot in three aligned views with its dimensions, the 24 joints, the components, the bill of materials and the list of the software, generated from the parameter file and from the hardware page.
- 2026-12-20, to the session, after the design of the emulator was explained with its four views: "prosegui". Read as the go of decisions 1.13 and 1.14: the design is accepted as written and the code of phase 2 starts. Decision 1.15 (who can see the repository) is not answered by it: nothing is created on GitHub and nothing is pushed.
- 2026-12-21, to the session, after the body had walked in the emulator and its replay was shown: "pubblica tutto su github, chiamalo brody, e fai un workflow per le github pages". It answers decision 1.15: the repository is public, its name is `brody`, and the site of the runs is published on GitHub Pages (task 2.14).
- 2026-12-21, to the session, four messages one after the other: "sensori di pressione pneumatici sulle estremita' ?" "8x Hx710B ?" "8 mini palloncini di gomma rigida, collegati a un tubo" and "e ogni tubo al suo sensore". They are an idea for [D8](#d8-the-floor-is-felt-through-the-feet), not yet a decision: a small bulb of stiff rubber on each foot and a hose to a pressure sensor on the body. It became [decision 1.16](tasks.md#phase-1-the-users-decisions), open.
- 2026-12-21, to the session: "sono previsti accelerometro e altri sensori di equilibrio ?". The answer was the inertial sensor and the distance sensors of phase 6, and the proposal to fake them in the emulator together with the pressure of the feet. The user: "ok, perfetto, includiamoli nel software da subito. dobbiamo trainare una nostra rete o cosa, per brody ?". Decision 1.16 is answered for the software: tasks 2.18 and 2.19, [D13](#d13-the-senses-are-in-the-software-before-they-are-in-the-hardware), which also answers the second question: no network is trained for the body.
- 2026-12-21, to the session, which had said that two pushes were waiting for a go: "sei totalmente autonomo". Read as: the plan, the task branches, their pull requests and the merge after the independent check are pushed without asking each time. It does not cover the purchases, which stay the user's, nor a new rewrite of the history or the removal of something already published, which are done only on request.
- 2026-12-21, to the session: "come sa se e' andato a sbattere? non lo sa, vero ?". It is right for the body: a leg that hits something shows it in the load of its servos, the body does not. Registered as finding F10; the fifth reflex of [D14](#d14-the-ground-reflexes-first-a-learned-gait-only-if-it-beats-them) is the software answer.
- 2026-12-21, to the session, with the address of a seller's page: "futura stampante": a Bambu Lab A1 Combo. It answers the open half of [decision 1.5](tasks.md#phase-1-the-users-decisions): the bed is 256 mm, larger than the 180 mm the parts are designed for.
- 2026-12-21, to the session, after hearing that networks are used where the ground is difficult: "ah ecco, beh, noi vogliamo addattarci al terreno", then, asked how far: "si certo piccoli gradini, non le scale di casa". Adapting to the ground of a home becomes goal 8 of the proposal and G17: [D14](#d14-the-ground-reflexes-first-a-learned-gait-only-if-it-beats-them), decision 1.17, tasks 2.20 to 2.22.

## What runs where

```mermaid
flowchart LR
  subgraph srv["Home server (bro)"]
    orch["Orchestrator"]
    ptz["Pan/tilt control"]
    heart["The heart: the bond with each person"]
    drv["Body driver (uses brody's client)"]
    orch -- "stop, stand, sit, come, turn" --> drv
    orch -- "who was seen, who spoke" --> heart
    heart -- "look, greet, follow, come near" --> drv
    ptz -- "where the person is" --> drv
  end
  subgraph body["brody"]
    ctl["Body controller (ESP32-S3): core, safety, Wi-Fi"]
    hub["Leg hub: power, fuses, two buses"]
    legs["8 legs, 24 servos"]
    sens["Inertial sensor, distance sensors, battery monitor"]
    ctl --> hub --> legs
    sens --> ctl
  end
  subgraph head["Head: bro's camera (not modified)"]
    cam["Microphone, speaker, video, pan/tilt"]
  end
  drv -- "body protocol over Wi-Fi: velocity, posture" --> ctl
  ctl -- "state and telemetry" --> drv
  cam -- "audio and video over Wi-Fi, as in bro" --> orch
  hub -- "5 V" --> cam
```

| Component | Head (camera) | Body controller | Home server | Brain (LLM) |
|---|---|---|---|---|
| Microphone, speaker, video, pan/tilt | yes | | | |
| Leg kinematics, gaits, standing up and sitting down | | yes | | |
| Reflexes: stop on an edge, on a lost link, on a hot servo, on a low battery | | yes | | |
| Wake word, speech, vision, as in bro | | | yes | |
| From a spoken command to a movement; following a person | | | yes | |
| The bond: who brody is attached to and what it wants to do about it | | | yes (a module from brody) | |
| Conversation | | | | yes |

The rule is the same as in bro: the thing on the robot is small and does one job, and everything heavy is on the server. The difference is that the body must not depend on the network to stay upright, so everything that keeps it safe runs on the controller.

## The bond

The user asked that brody "develop affection" and follow them. In this design affection is a mechanism: a number, the **bond**, that brody keeps for each person it knows, and a list of things that the body does when the bond is high enough. It can be read, tested and reset. It is not a claim that brody feels something.

**How it grows.** The bond is a number between 0 and 1, kept on the home server and saved on disk. It grows a little on every day in which brody and the person were together: the person was seen, spoke to it, called it, was followed by it. It fades slowly when the person is away, and never back to zero: brody does not forget. The speeds are parameters. The starting values are a choice of this design, not a measurement: about two weeks of daily company to reach the top level, about a month of absence to lose one.

**What it changes.**

| Level | Bond | What brody does for this person |
|---|---|---|
| Stranger | below 0.2 | It obeys the spoken commands. The head looks at who speaks. |
| Known | from 0.2 | While it rests, the head follows the person around the room. When they speak to it, it answers with a small movement of the body. |
| Friend | from 0.5 | When they come back after an absence it stands up and greets them. "Follow me" works, and it keeps closer than it does with a stranger. |
| Its person | from 0.8, one person at a time | When they leave the room it follows without being asked, and it lies down near them, facing them. |

**The body language.** A few short movements that the body runs by itself, because their timing is fine: a greeting (the body wiggles), a bow, a lean towards the person, a look up (the body tilts so that the head sees the face), a slow way of lying down. Each one is a sequence of postures in the core and passes the same checks as a gait: stable, inside the joint limits, under the torque threshold. The server asks for one by name.

**Where it lives.** The bond and its rules are a small module in brody's repository, the heart (`heart/`). It is pure logic: events go in (a person was seen, spoke, called; a day passed) and wishes come out (look, greet, follow, come near, rest). bro's server feeds it and passes its wishes to the body driver, which may refuse them (see the limits). The brain receives the level as context, so that what bro says agrees with what the body does, but it does not compute it. Who a person is comes from bro ([decision 1.11](tasks.md#phase-1-the-users-decisions)).

**Rejected.** Leaving affection to the character of the LLM: it would be words without a body, different at every run, and no test could check it. A model that learns it: there is nothing to train it on.

**The limits.** A robot that follows you is also a robot under your feet.

- It never comes closer than 0.8 m to a person who is walking, and it does not stop right behind them.
- "Stop" and "stay" always win, and "stay" holds until "come".
- It takes no initiative in the quiet hours that the user sets, with a low battery or with warm servos ([decision 1.12](tasks.md#phase-1-the-users-decisions)).
- It follows for minutes, not for hours: a charge is about half an hour of walking. After a walk it lies down near its person and follows them with the head, which costs almost nothing and makes no noise. Most of the affection is shown at rest.
- It attaches only to people who were introduced to it by name. What identifies a person stays on the home server, as bro's privacy rule says.

**The measurement.** A scripted fortnight, in the spirit of bro's fake day: the heart is fed two weeks of events of two people, one who lives with brody and one who visits twice, and the test checks the level that each reaches and what brody does for each ([task 8.2](tasks.md#phase-8-the-bond-brody-follows-its-person-and-grows-attached)). Then the real robot, in the demonstration of task 8.7.

## The emulator

The place where the work is done before the hardware exists, and after. The user asked for it: "un emulatore su cui lavorare, con rendering 2d in diversi piani di prospettiva e replay run da CI tipo 'bro'". The pattern is the one of [bro's emulation](https://github.com/gdassori/bro/blob/main/docs/emulation.md): a fake world around the real code, a written format for a run, a static site that replays it.

This section is the overview. The design in detail, piece by piece, is the [emulation page](../emulation.md).

**What is real and what is fake.**

| Piece | In the emulator |
|---|---|
| The core: kinematics, gaits, posture, states, safety | Real: the same C files, built for the PC |
| The driver of the servo bus | Real: the same C file; its serial port is the fake bus |
| The body protocol | Real: the emulated body answers on a WebSocket as the robot will |
| The servos | Fake: the memory table and the packets of the real ones; speed, load, current, voltage and temperature are computed from the parameter file |
| The buses | Fake: one wire, half-duplex, with the time of each byte at 1 Mbit/s counted on a virtual clock |
| The floor | Fake, in two versions (below) |
| The controller | The PC at first; later the real firmware image in QEMU, if the check of [task 2.15](tasks.md#phase-2-core-and-emulator-no-hardware-no-money) says that it can be done. As many controllers as the parameter file says |
| The server, the head, the person | Scripted by the scenario: commands, a person who walks in the room, a link that drops |
| Faults | Scripted: a silent servo, a leg without power, a noisy line, a low battery |

**The program of the robot, without the machine under it.** The control loop, the handling of the protocol messages and the watchdogs are a third library in portable C, `body/`, next to the core and the driver. It asks five things of the machine it runs on (bytes out, bytes in, the time, the servos' power, the messages); the firmware answers them with the chip, the emulator with its fakes ([the line between real and fake](../emulation.md#the-line-between-real-and-fake)).

**Two floors.** The first is quasi-static: the feet that carry weight do not slip, the body's pose follows from them, the weight is shared among the feet on the floor, and the torque of each joint follows from the statics. It is fast, it needs no display, and the same seed gives the same bytes, so it is the one that runs on every change. It does not know inertia, impacts or slipping: a body that tips and feet that fight each other are reported as events, not simulated. The second floor is a physics engine (MuJoCo) behind the same interface, for what the first cannot know; gate A is measured on it ([task 2.6](tasks.md#phase-2-core-and-emulator-no-hardware-no-money)). Where the older parts of this plan say "the simulator" they mean the emulator on the second floor, and "the simulated body" is the emulated one.

**A run.** A scenario is a script with a clock: commands from the server, events of the world, faults, and checks. A run leaves a folder with `run.json` (who, when, which commit, the checks with their outcome, the timeline, the series over time) and `trace.json` (at a fixed rate: the pose of the body, the position of every joint and foot, which feet carry weight, the centre of mass and the support polygon). The format is a written contract ([task 2.9](tasks.md#phase-2-core-and-emulator-no-hardware-no-money)), as in bro, so that the emulator and the site can change independently.

**Views on flat planes.** The site draws the run on three planes, from the positions in the trace and with no 3D engine. **From above**: the feet and which ones carry weight, the support polygon and the centre of mass inside it, the path walked, and the person with the distance of 0.8 m when there is one. **From the side** and **from the front**: the height of the body, the lift of each foot, roll and pitch. A fourth, oblique view shows the same points on a tilted plane. Next to the views: the state, the command in force, the load and the temperature of each servo, the errors on the bus, the power. One clock moves everything, and the controls are those of bro's replay: play and pause, five speeds, a slider, previous and next event, the keyboard. The replay never starts by itself, and without JavaScript the page shows the first instant and all the numbers.

**Replay of the runs of CI.** Every pull request runs the scenarios. The run folder and the built site are kept as artifacts, and `make replay RUN=<number>` brings one to the PC and opens it. On the main branch the site keeps the history of the runs. A scenario that fails in CI is looked at, not guessed from a log ([task 2.14](tasks.md#phase-2-core-and-emulator-no-hardware-no-money)).

**Live.** The same emulator runs in real time with the same three views in the browser, and `brodyctl --emu` drives it as it will drive the robot ([task 2.16](tasks.md#phase-2-core-and-emulator-no-hardware-no-money)).

**What the emulator cannot tell.** Whether the plastic bends, how much play the gears have, how hot a real servo gets (its thermal model is an estimate until gate B), how the Wi-Fi behaves, how loud the legs are. The gates exist for these.

## The decisions

### D1. One controller

**Choice.** One ESP32-S3 drives all 24 servos, reads the sensors and talks to the server.

**Rejected.** One microcontroller for each servo (the chat): it adds 31 chips, a bus between them and a board to hold them, and takes nothing away, because the position loop is already inside each servo. A controller for each leg: eight firmwares to keep in step for a problem that does not exist.

**The claim and its measurement.** The claim is that one cycle of the bus fits many times in a control loop of 50 Hz (20 ms). The estimate is in [The robot in numbers](#the-robot-in-numbers); the measurement is [task 5.2](tasks.md#phase-5-the-body-walks-on-a-cable-second-purchase-blocked-until-gate-b-and-the-go-of-18) on the real bus. The arithmetic of the legs is no load at all: 24 inverse kinematics are a few hundred trigonometric functions for each cycle.

**More than one, if a measurement asks for it.** The user allows two or more controllers ("se necessario usiamo anche 2 o piu' ESP32", 2026-12-20). The starting point stays one. A second controller is added when a number says so: the time on the bus counted byte by byte in the emulator ([task 2.11](tasks.md#phase-2-core-and-emulator-no-hardware-no-money)), the processor time measured on the real chip (task 5.2), or pins and serial ports that run out when the sensors arrive (phase 6). The first split to try is by job and not by leg: one controller keeps the two buses and the gait, the other keeps the Wi-Fi, the protocol and the sensors, with a serial link between them, so that the gait never runs on two clocks. Which controller owns what is written in the parameter file, and the emulator runs as many controllers as the file says: a split can be tried before it is soldered.

### D2. One core in C, three places where it runs

**Choice.** Kinematics, gaits, posture, the state machine and the safety rules are a library in portable C with no input and no output (`core/`). It is linked in three programs: the emulator, a program on the PC that drives real servos through a USB adapter, and the firmware.

**Rejected.** A Raspberry Pi on the robot with everything in Python: faster to write, and the emulator would share the code for free, but it adds a boot of half a minute, a memory card that does not like power cuts and a second computer to keep updated. The gait on the home server: a late Wi-Fi packet would be a stumble and a lost one a fall. Two implementations, Python for the emulator and C for the robot: the emulator would then prove nothing about the robot.

**The claim and its measurement.** The claim is that what passes in the emulator behaves the same on the robot. It is checked twice: the tests of the core are the same files on the host and in the firmware build ([task 5.1](tasks.md#phase-5-the-body-walks-on-a-cable-second-purchase-blocked-until-gate-b-and-the-go-of-18)), and the gates B and C put the real run next to the emulated one.

### D3. Rest is the normal state

**Choice.** When it is not moving, brody lies on its belly with the servos switched off: not only their torque, their power too, through a switch on the leg hub that the controller drives. Standing still is not a resting state: it is allowed for a limited time, then the body sits down.

**Why.** Three problems go away together. Noise: bro's weakest point is its microphone, and 24 servos that hold a weight hum. Power: holding the body up costs tens of watts, and even with the torque off the electronics of 24 servos would draw more than the head ([estimate](#the-robot-in-numbers)); lying down with the servos unpowered costs only the head and the controller. Heat: the servos cool down.

**The measurement.** Power standing and at rest: [gate C](#the-gates) and [task 6.1](tasks.md#phase-6-battery-sensors-and-safety-third-purchase-blocked-until-gate-c-and-the-go-of-18). Noise: [task 4.6](tasks.md#phase-4-one-leg-on-the-bench-first-purchase-blocked-until-gate-a-the-go-of-18-and-the-delivery).

### D4. Faults are contained by fuses and by two buses

**Choice.** Each leg takes its power from the leg hub through its own fuse. The power never passes through the bus adapters, which carry only the data. The servos are on two data buses, and the legs alternate between them: the four legs that stand together in the tetrapod gait are on the same bus.

**What it gives.** A short circuit in a servo or in a cable opens the fuse of that leg and the other seven keep their power. A dead leg is lifted and the body walks on seven ([task 5.7](tasks.md#phase-5-the-body-walks-on-a-cable-second-purchase-blocked-until-gate-b-and-the-go-of-18)). If a whole bus stops, the four legs of the other bus are spread around the body and can lower it to the floor.

**What it does not give.** A servo that holds its data line low stops its bus: four legs go deaf and the body can only sit down. This is accepted. Isolating each leg's data line needs a switch for each leg, and that is the kind of part this design removed.

**Rejected.** The resistors of the chat, for the reason in the table above.

**The measurement.** The fuse test of [task 5.3](tasks.md#phase-5-the-body-walks-on-a-cable-second-purchase-blocked-until-gate-b-and-the-go-of-18) and the pulled cable of task 5.7.

### D5. No custom board

**Choice.** A development board for the ESP32-S3, the ready-made adapters for the servo bus, ready-made voltage converters, and one hand-wired board, the leg hub, which is connectors, fuses and thick wire. A printed version of the leg hub is a possible later task and it would be a simple two-layer board.

**Rejected.** The four-layer board with thick copper of the chat: about 300 € and a month for something that a first mistake in the schematic makes useless.

### D6. The server talks to the body, in velocities

**Choice.** The controller listens on the home network and the server connects to it. The messages are JSON over a WebSocket. The server sends a velocity (forward, sideways, turn) and a posture (height, tilt); the body answers with its state and its telemetry. A velocity is valid for half a second: if it is not renewed the body stops. The draft is in [The body protocol](#the-body-protocol).

**Rejected.** Joint angles from the server: the real-time work would cross the Wi-Fi. MQTT: it needs a broker for a conversation between two parties. Plain UDP: the order and the reconnection would have to be written by hand; it can come back if the measured delay of the stop is too long ([task 6.5](tasks.md#phase-6-battery-sensors-and-safety-third-purchase-blocked-until-gate-c-and-the-go-of-18)).

### D7. One parameter file

**Choice.** Leg lengths, joint limits, mounting angles and masses are written once, in `params/robot.toml`. The C header of the core, the model of the simulator and the printed parts are generated from it.

**Why.** The usual way such a robot goes wrong is a leg that is 80 mm in the code and 85 mm in the plastic. A command checks that the three agree ([task 2.2](tasks.md#phase-2-core-and-emulator-no-hardware-no-money)).

### D8. The floor is felt through the feet

**Choice.** Each foot ends in a small hollow bulb of stiff rubber. A thin hose runs inside the leg to a pressure sensor on the body, one for each foot (a 40 kPa sensor read by an HX710B converter). The controller reads eight pressures: it knows which feet carry weight and how much. The load that the servos report stays as a second, coarser sign of the same thing, and takes over for a foot whose hose leaks.

**Why.** No wire crosses a joint. A force for each foot gives the point where the weight of the body falls, which is what balance is about; the load of a servo can only say that something pushes back. The bulb also grips the floor.

**In the software from the start.** The user decided on 2026-12-21 that these sensors and the inertial sensor enter the software now ([D13](#d13-the-senses-are-in-the-software-before-they-are-in-the-hardware)): the emulator has them before any part is bought.

**The measurement.** It is a claim until [gate B](#the-gates), which counts how many touches are detected and how late, with both signs side by side on the real leg: two sensor modules and an assortment of bulbs go on the test leg, bought with the first purchase on the user's go, like every purchase. The eight real feet are decided on that measurement. If the bulbs fail the gate, the load of the servos stays the only sign and a switch in each foot comes back as a change of plan. What is known and what is an estimate about the parts is in [decision 1.16](tasks.md#phase-1-the-users-decisions).

### D9. The head is a passenger

**Choice.** The camera sits on top of the body, near the centre, on an adapter plate. It takes 5 V from the body. There is no data wire between the camera and the controller: both talk to the server, each on its own.

**Why.** The camera's firmware is bro's work and has its own risks. A body that needs nothing from it can be built and tested before the camera is even flashed, and bro without the body stays exactly what it is.

### D10. Power

**Choice.** The servos take the pack's voltage directly. A converter makes 5 V for the head and the controller. During development the pack is replaced by a bench power supply on a cable: the battery arrives only in phase 6, when the measured power says how big it must be. The numbers and the parts are in [The robot in numbers](#the-robot-in-numbers) and in the [hardware page](../hardware.md).

**Rejected.** A LiPo pack without protection inside a robot that is charged in a living room ([decision 1.6](tasks.md#phase-1-the-users-decisions) leaves the choice to the user).

### D11. The driver of the servo bus is ours

**Choice.** The firmware talks to the servos with a small driver written for this project: ping, read, write, and the two commands that address all the servos of a bus at once. The bench tools on the PC use the maker's Python library, which is under the MIT license.

**Rejected.** The Arduino library that everybody uses for these servos: it is under the GPL-3.0, and linking it would decide the license of the whole firmware before the user has decided it ([decision 1.9](tasks.md#phase-1-the-users-decisions)).

**The measurement.** The driver is a library in portable C with the serial port behind a few functions, so that the same file is tested against the fake servos of the emulator on the PC ([task 2.11](tasks.md#phase-2-core-and-emulator-no-hardware-no-money)), and on the real bus by the count of failed packets of [task 5.2](tasks.md#phase-5-the-body-walks-on-a-cable-second-purchase-blocked-until-gate-b-and-the-go-of-18).

### D12. The emulator comes first

**Choice.** The body exists first as an emulator: fake servos on fake buses, a fake floor, and the real code on top of them ([The emulator](#the-emulator)). Every run leaves a folder in a written format; a static site draws it in three views and replays it; the runs of CI are kept and can be replayed the same way. This is how bro works on its camera, and the site is built on the same pattern.

**Rejected.** Only a physics simulator: it answers the question of the torque, but it does not exercise the bus driver, the faults or the protocol, which is where most bugs of a firmware live. A 3D viewer: it needs a display or a graphics card in CI, it shows less than three flat views with numbers on them, and the picture of a run would no longer be something that a test can check. Waiting for the hardware to write the firmware: the user asked for the opposite ("voglio che iniziamo a lavorare anche senza hardware").

**The claim and its measurement.** The claim is that a run in the emulator predicts the real one. It is checked where the hardware arrives: gate B compares the current and the temperature of one real leg with the emulated ones, gate C puts the real walk next to the emulated one, and what differs goes back into the emulator's parameters (task 4.5). Until then every number that comes out of the emulator is an estimate, and the pages say so.

### D13. The senses are in the software before they are in the hardware

**Choice.** Two senses enter the core and the emulator now: the pressure of the eight feet and the attitude of the body from an inertial sensor. The border between the body and its machine grows by one function, `sense`, which gives the latest readings and their age. The firmware will fill it from the converters and from the inertial sensor; the emulator fills it from its floor.

**What the emulator fakes.**

| Sense | Comes from | Model | Rate | Estimates until the real parts |
|---|---|---|---|---|
| Pressure of each foot, eight values | the vertical force of the foot on the floor | the part of the force that the air carries, divided by the area that touches, cut at the 40 kPa of the sensor; noise and a slow drift; a hose can be made to leak, as a fault | 40 samples a second, the eight together | the area that touches (4 cm²), the part that the rubber wall carries (20 %), the noise and the drift |
| Attitude of the body | the pose of the body on the floor | roll, pitch and yaw, the turn rates, the direction of gravity; noise and a small bias | 100 samples a second | the noise and the bias; the first floor has no dynamics, so the accelerations are those of a slow body until the second floor (task 2.6) |

**What the body does with them.**

1. **Touch.** A foot touches when its pressure passes a threshold above its zero. The zero is taken again at every swing, when the foot is known to be in the air, so a slow leak or a warm hose does not matter.
2. **Where the weight falls.** The centre of pressure, from the eight readings, goes in the telemetry and in the run, next to the true one of the floor.
3. **Turned over.** The attitude past 45° for 0.2 s is a fault: the torque is off within 0.5 s.
4. **Level on a slope.** Standing on a floor inclined by 10°, the body turns its posture slowly until the attitude is within 2° of level.
5. **A foot that finds no floor** when it should carry is reported as an event. What to do about it is decided with the edges (task 6.3).

Points 3 and 4 are the goals of task 6.4, reached here in the emulator first; 6.4 keeps the real sensor.

**No network to train, for this.** Walking and balance are geometry, fixed gaits, a few thresholds and slow loops. With eight legs the body is stable without a learned policy, and every rule can be read and tested in the emulator. What is learned lives in bro (speech, vision, the brain) and comes already trained. Every sense is written in the run folder, so the runs are the data if a learned part is ever wanted, for example to tell a caress from a push.

**Rejected.** Waiting for the hardware to write the balance: the emulator exists to avoid that. A learned gait as the first step: on uneven ground it may earn its place, after the reflexes and judged against them ([D14](#d14-the-ground-reflexes-first-a-learned-gait-only-if-it-beats-them)).

**The measurement.** In the emulator, the checks of [tasks 2.18 and 2.19](tasks.md#phase-2-core-and-emulator-no-hardware-no-money). On the real leg, gate B.

### D14. The ground: reflexes first, a learned gait only if it beats them

**Choice.** brody adapts to the ground of a home in two steps. The first is a set of reflexes in the core, built on the senses of [D13](#d13-the-senses-are-in-the-software-before-they-are-in-the-hardware). The second, later, is a small network trained in the emulator, which is kept only if it does better than the reflexes on the same grounds and by the same checks.

**The reflexes.**

1. **Touchdown by feel.** In the last part of its swing a foot goes down until its sensor says that it touches, within a limit below and above the floor it expects; the stance keeps the height it found. A sill, a carpet and a small step are taken this way.
2. **Level while walking.** The body keeps its attitude level and its height over the mean of the feet that carry, also on a slope and across a step.
3. **A foot that touches too early**, because something is in its way, is lifted higher and tried again.
4. **A foot that finds nothing** within the limit stops the walk: it is an edge until proved otherwise.
5. **Pushing against something.** The body does not feel a bump: at walking pace the shock is too soft for the inertial sensor, and the distance sensor that looks forward sees a narrow cone. But when the body is held, the legs that carry push without moving it: the load of their coxa servos rises on the same side and the feet begin to slip. That is taken as an obstacle: the walk stops and the body takes half a step back.

**The grounds.** A door sill 15 mm high, a step of 20 mm up and down, a ramp of 10°, a carpet (a raised area that gives a little). They are scenarios of the emulator, with the same checks as the flat walk: no tip, no slip, the centre of mass inside the support, the attitude near level.

**The learned gait.** Inputs: the senses and the command. Outputs: corrections to where the feet go. It is trained on the second floor (task 2.6) on random grounds, exported to C with fixed weights and no dynamic memory, and runs in the core behind a switch, so that the reflexes stay the fallback and the safety rules stay rules. It needs the second floor and the scenarios of the reflexes first, to be trained and to be judged.

**Why this order.** The reflexes are what an insect does, can be read and tested one by one, and need nothing but the senses. The servos are slow and commanded in position, so the ground that this body can take is modest whatever decides the steps; a network cannot give the legs what the motors do not have. If it still does better, the numbers will say so.

**Rejected.** The stairs of the house: a leg of 190 mm does not climb a step of 170. Training on the real robot: it wears the servos and cannot be replayed.

**The measurement.** Goal G17, tasks 2.20 to 2.22.

## The robot in numbers

Every number in this section is an estimate made from the makers' figures. None is measured. The sources of each figure are in the [hardware page](../hardware.md), their conflicts in [Checks against the sources](#checks-against-the-sources), and each estimate names the task that replaces it with a measurement.

### Mass

| Part | Mass | Where the number comes from |
|---|---|---|
| 24 servos | 1,680 g | 70 g each: the heavier of the two published figures (55 g and 69 to 70 g) |
| Head | 300 g | the heavier of the two cameras, about 290 g in the shop listings |
| Battery | 400 g | 3S packs of 5 Ah weigh from 337 to 440 g |
| Printed parts | 700 g | a guess: eight legs of about 65 g and a body of about 180 g; the CAD replaces it (task 3.4) |
| Controller, leg hub, converter, sensors, wiring | 280 g | a guess |
| Screws and inserts | 100 g | a guess |
| **Total** | **3,460 g** | |

The budget is **3.5 kg** (goal G12). With servos of 55 g and the lighter camera the same robot is about 3.0 kg. The first thing that is weighed at the delivery is a servo (task 4.5).

A check against a product: a hexapod sold by one of the makers of this servo has 18 servos of the same size and torque, weighs 2.1 kg and declares a payload of 1 kg. That is 3.1 kg on three legs at a time, about 1.0 kg for each leg on the floor. brody at 3.5 kg on four legs at a time is at 0.9 kg. It is a maker's claim about a product whose servo is not named, so it says that the load is of the usual kind, and nothing more.

### Torque

The servo that works most is the one at the femur. Its torque is the share of the weight on that leg times the horizontal distance between its axis and the foot, which in the starting stance is 9 cm.

| Situation | Legs on the floor | Load on each | Torque at the femur | Share of the stall torque (30 kg·cm) |
|---|---|---|---|---|
| Standing | 8 | 0.44 kg | 3.9 kg·cm | 13 % |
| Wave gait | 6 | 0.58 kg | 5.3 kg·cm | 18 % |
| Tetrapod gait | 4 | 0.88 kg | 7.9 kg·cm | 26 % |

The maker gives the 12 V variant a rated torque of 10 kg·cm, one third of the stall torque. [Gate A](#the-gates) asks for 25 %, that is 7.5 kg·cm. So the wave gait passes with room, and the tetrapod gait is on the line: with these heavy numbers it fails by a little, and it passes at 3.3 kg or with the feet 8.5 cm out. This is why gate A exists and why the wave gait is in the plan from the first day.

These are static shares, on a flat floor, with the weight spread evenly. A body that walks is less kind. The simulator replaces this table (tasks 2.6 and 2.7).

The starting geometry of a leg is 45 mm for the coxa, 75 mm for the femur and 115 mm for the tibia. These are values to start the parameter file with, chosen by eye for a robot of this size: no source confirms them, and gate A tunes them.

### Power

The torque constant of the servo is about 11 kg·cm for each ampere (30 kg·cm at 2.7 A).

| State | Estimate | How it is made |
|---|---|---|
| Rest, servos unpowered | about 5 W | the head at 3.5 W (one shop listing, for one of the two cameras), the controller at 1 W (a guess), the losses of the converter |
| Rest, servos powered with the torque off | up to 9 W more | 24 servos × 30 mA × 12 V; 30 mA is the idle current that a shop gives for the 12 V variant |
| Standing | 30 to 55 W | eight femurs at 0.35 A, the tibias at a third of that, the idle current: about 4.4 A at 12 V; the friction of the gears lowers it by an amount nobody published |
| Walking | 40 to 85 W | four to six loaded legs and the legs that swing; two hexapods of this class declare about an hour on packs of 27 and 39 Wh, which would be 30 to 40 W |

What follows from it:

- **At rest the servos lose their power, not only their torque** ([D3](#d3-rest-is-the-normal-state)). Left powered, their electronics alone would use twice what the head uses.
- **A 3S pack of about 5 Ah holds about 55 Wh.** That is from 40 minutes to more than an hour of walking and about 9 hours of rest. Goals G5 and G6 are set below these estimates, at 30 minutes and 8 hours, and [task 6.1](tasks.md#phase-6-battery-sensors-and-safety-third-purchase-blocked-until-gate-c-and-the-go-of-18) measures them.
- **The peak is far above the average.** A stalled servo draws 2.7 A, and 24 of them would ask for 65 A. The torque limit in each servo, a fuse of about 5 A for each leg and a main fuse of 20 A keep the peak where the wires can take it. A bench supply of 10 A is enough for one leg; what gate B measures says whether the whole body needs a bigger one.

### Time on the bus

One bus has 12 servos and runs at 1 Mbit/s. Writing the acceleration, target position, time and speed of all 12 is one packet of 104 bytes: 1.04 ms (the maker's library sends 7 bytes for each servo; the first count of this page, 92 bytes, had forgotten the acceleration: found by task 2.10). Asking all 12 for position, speed, load, voltage and temperature is one packet of 20 bytes, 0.2 ms, and twelve answers of 14 bytes, 0.14 ms each, plus the time each servo waits before it answers, which is not in the sources. With 0.3 ms for each wait, the whole exchange takes about 6.5 ms of the 20 ms of a cycle (6.52 ms measured on the virtual clock of the emulator, task 2.10). The two buses run at the same time on two serial ports of the controller. [Task 5.2](tasks.md#phase-5-the-body-walks-on-a-cable-second-purchase-blocked-until-gate-b-and-the-go-of-18) measures it.

## The seams

| Seam | Between | Contract | Where it is written | Who owns it |
|---|---|---|---|---|
| Body protocol | home server ↔ body controller | JSON messages over a WebSocket, versioned | [draft below](#the-body-protocol), then `body-protocol.md` (task 2.8) | brody |
| Servo bus | body controller ↔ servos | the maker's serial protocol and memory table | [hardware page](../hardware.md#the-servo) | the maker |
| Parameters | `params/robot.toml` → core, emulator, printed parts | generated files, checked by a command | task 2.2 | brody |
| Run format | emulator → report site and CI | `run.json` and `trace.json`, with a schema number | `run-json.md` (task 2.9) | brody |
| Head mount | body ↔ camera | an adapter plate for each camera model, 5 V on a USB cable | tasks 3.2 and 7.1 | brody |
| Spoken commands | bro's orchestrator → body driver | a fixed list of commands ([decision 1.7](tasks.md#phase-1-the-users-decisions)) | bro's plan | bro |
| Following | bro's pan/tilt control → body driver | the head's pan angle and the person's size become a velocity | bro's plan (task 7.4 here) | bro |
| Listening rule | body state → bro's half-duplex | the flag `moving` in the telemetry | task 7.3 | bro |
| Who is who | bro's vision and voice → the heart | events with the person's name and a confidence: seen, spoke, called | bro's plan (task 8.3 here) | bro |
| The heart | events → wishes | a Python module of brody that bro's server loads; its state is one file on the server | task 8.2 | brody |

**Order.** The protocol and the simulated body come first (task 2.8). bro's driver is then written against the simulated body, so that it does not wait for the hardware. The real body replaces the simulated one without any change on bro's side: that is what the contract is for.

**Versions.** Every message carries the protocol version. The body refuses a version it does not know. The client package lives in brody's repository and bro pins the version it uses.

## The body protocol

Draft of version 0. The full contract is task 2.8.

| Direction | Message | Fields | Meaning |
|---|---|---|---|
| server → body | `hello` | `v`, `token` | Opens the session. One client at a time may command; the others may only read. |
| server → body | `stand`, `sit` | | Stand up; lie down and switch the torque off. |
| server → body | `twist` | `vx`, `vy` in m/s, `wz` in rad/s | Walk at this velocity. Valid for 0.5 s. |
| server → body | `pose` | `z` in m, `roll`, `pitch`, `yaw` in rad | Height and tilt of the body while it stands. |
| server → body | `gesture` | `name` | A short movement of the [body language](#the-bond), while standing: `greet`, `bow`, `lean`, `look_up`. Added by task 8.1. |
| server → body | `stop` | | Feet on the floor, now. It is never queued behind other messages. |
| body → server | `state` | `state`, `moving`, `fault` | Sent at every change. |
| body → server | `telemetry` | battery, attitude, contact and load of each leg, hottest servo; the pressure of each foot, the touch as sensed, which sensors are trusted, the centre of pressure, roll and pitch as sensed, the age of both senses | Ten times a second. |
| body → server | `event` | `kind`, `detail` | An edge, a low battery, a lost leg, a fault. |

The states are `rest`, `standing up`, `standing`, `walking`, `sitting down` and `fault`.

| From | Event | To |
|---|---|---|
| `rest` | `stand` | `standing up`, then `standing` |
| `standing` | `twist` different from zero | `walking` |
| `walking` | `stop`, a zero `twist`, or no `twist` for 0.5 s | `standing` |
| `walking` | an edge or an obstacle ahead | `standing`, with an `event` |
| `standing` | `sit`, no link for 5 s, a low battery, or standing still for too long | `sitting down`, then `rest` |
| any | a hot or overloaded servo, a bus that does not answer | `sitting down`, then `fault` |
| any | tipped over | `fault`, torque off at once |
| `fault` | `sit` after the cause has gone | `rest` |

## The gates

A gate is a measurement that must pass before the next purchase. The numbers below are the thresholds that the tasks check.

| Gate | When | What is measured | Passes if |
|---|---|---|---|
| **A** | Before any purchase (task 2.7) | The simulated robot walks 2 m and stands up and sits down, with the masses from the CAD. | For every joint the RMS torque is at most 25 % of the servo's stall torque and the peak at most 60 %; the centre of mass stays at least 20 mm inside the support polygon; the total mass is within the [budget](#the-robot-in-numbers). |
| **B** | Before the second purchase (task 4.4) | One real leg carries its share of the weight through ten minutes of walking cycles. | No servo goes above 55 °C or more than 25 °C above the room; no protection trips; the measured current is within 30 % of what the simulator predicted; the touch of the floor is detected at least 95 times in 100 within 50 ms, with no false touch while the foot is in the air. |
| **C** | Before the third purchase (task 5.6) | The whole body walks on a cable. | Goals G1 to G4 below hold on the real robot; the average power while walking and while standing is written down, and the battery is sized from it. |

**Why 25 %.** A small geared servo can give its stall torque only for a moment; what it can hold for minutes without overheating is a fraction of it. The maker rates this servo at one third of its stall torque. The gate asks for one quarter, to leave room for what the simulator does not know, and gate B replaces the rule with a temperature measured on the real part.

**Why 55 °C and 60 °C.** The servo switches its own torque off above 70 °C. The thresholds of gate B and of goal G4 stay below that with a margin, because a body whose legs go limp by themselves falls.

## Measurable goals

| # | Goal | Target | Checked by |
|---|---|---|---|
| G1 | Stand up and sit down | Ten cycles in a row without a fault | task 5.5 |
| G2 | Walk straight | 2 m in at most 30 s, ending at most 20 cm off the line | tasks 2.7, 5.6 |
| G3 | Turn on the spot | 360° in at most 30 s, the centre moving at most 15 cm | task 5.6 |
| G4 | Stay cool | No servo above 60 °C after ten minutes of walking | task 5.6 |
| G5 | Walking time on one charge | At least 30 minutes | task 6.1 |
| G6 | Rest time on one charge, with the head on | At least 8 hours | task 6.1 |
| G7 | Stop | Feet at rest within 0.2 s of the command | task 6.5 |
| G8 | Edges and walls | Stops at least 5 cm before an edge and 10 cm before a wall, twenty times out of twenty | task 6.3 |
| G9 | Lost link | Stops within 0.5 s, sits within 6 s | task 5.7 |
| G10 | Spoken stop | "stop" at 2 m works 9 times out of 10 while walking, or another way to stop is defined | task 7.3 |
| G11 | Following | Ends within 1.5 m of the person and facing them, 4 times out of 5; with two people in the room it follows its own, 4 times out of 5 | tasks 7.4, 8.4 |
| G12 | Mass | Within the budget of [The robot in numbers](#the-robot-in-numbers) | task 3.4 |
| G13 | Money | Within the ceiling of 1,125 € set by the user | [hardware page](../hardware.md#budget) |
| G14 | The bond grows | In the scripted fortnight the person who lives with brody reaches the top level and the visitor stays a stranger; after a simulated month of absence the first has lost one level and not more | task 8.2 |
| G15 | Not under the feet | In the follow tests brody is never closer than 0.8 m to a walking person | tasks 8.4, 8.6 |
| G16 | Knowing its person | Of 20 appearances of its person it recognises at least 18; of 20 of someone else it mistakes at most 1 | task 8.3 |
| G17 | The ground of a home | Walks over a sill of 15 mm, a step of 20 mm up and down and a ramp of 10° with no tip, no slip above the threshold and the body within 5° of level | tasks 2.21, 5.6 |

## Safety

- **Fingers.** A servo of this size can pinch hard. The first power-on of every assembly is done with the feet in the air, and the first standing up with a hand on the switch.
- **Torque limits.** Each servo has a limit on its torque and on its angle stored in its own memory, below what the mechanics can take, so that a bug in the gait cannot drive a leg into the body with full force.
- **The switch.** One switch on the body cuts the power of the servos and leaves the head on. The `stop` of the protocol does not pass through the brain.
- **The battery.** A pack with its own protection, a main fuse, and charging with a person in the room until [task 6.2](tasks.md#phase-6-battery-sensors-and-safety-third-purchase-blocked-until-gate-c-and-the-go-of-18) has measured what happens when the robot is left plugged in.
- **Stairs.** Until the edge sensors of task 6.3 pass their check, the robot walks only on a floor without steps, or on a cable.
- **People and animals.** It weighs about as much as a small cat and it moves slowly, but it does not see what is under its feet. A foot that meets a resistance must give way (task 5.7).
- **Under the feet.** A robot that follows a person is something to trip over. The distance of 0.8 m and the other [limits of the bond](#the-bond) are enforced by the body driver, not by the heart, so that a bug in the affection cannot switch them off.

## Risks

| # | Risk | What we do about it |
|---|---|---|
| R1 | The servos overheat when they carry the body for minutes. It is the usual end of walkers made with hobby servos. | Gates A and B before the money; rest as the normal state; and the way back: shorter legs, the wave gait, six legs. |
| R2 | The noise of the legs makes bro deaf. | Rest as the normal state; the measurement of task 4.6; the rule of task 7.3. |
| R3 | The mass grows part by part. | The budget is a check that fails (task 3.4), and the simulator uses the real masses. |
| R4 | Printed parts bend or break; the gears have play and the body sways. | One leg on the bench before eight; the play is measured and goes into the model (task 4.5). |
| R5 | The Wi-Fi drops while walking. | The watchdogs of the protocol, tested by switching the Wi-Fi off (task 5.7). |
| R6 | bro's camera cannot be flashed, or bro is late. | Phases 2 to 6 need nothing from bro. Only phase 7 waits. |
| R7 | The project is dropped after the servos are bought. | Three purchases, the first of about 160 €. |
| R8 | One servo jams a data bus. | Two buses; the rest is accepted ([D4](#d4-faults-are-contained-by-fuses-and-by-two-buses)). |
| R9 | The battery. | [Safety](#safety) and decision 1.6. |
| R10 | The servo is one product of one maker. | The bus driver is one module of the firmware; the prices are in the hardware page with their date. |
| R11 | A person cannot stop the robot by voice while it walks. | The switch, the `stop` of the protocol from any device on the network, and the measurement of task 7.3. |
| R12 | The money is at the ceiling: about 1,110 € against 1,125 €, without shipping, and 175 € of it are estimates that nobody checked. | The servos are two thirds of the total. The ways down are in the [hardware page](../hardware.md#budget): no spare servos, the maker's own shop, six legs. The three purchases show the real prices one step at a time. |
| R13 | The servo does not like the voltage of a full pack: one source gives 6 to 12.6 V for the 12 V variant, another 4 to 14 V, and a full 3S pack is at 12.6 V. | The bench supply is set to 12.0 V. Before the battery is chosen, the over-voltage setting of the servos that were bought is read with the bench tool (task 6.1). |

| R14 | brody takes the wrong person for its own, or loses its person among others. | Goal G16; a wish to follow needs a confidence above a threshold; "stay" always wins. The choice of how a person is recognised is decision 1.11 and depends on bro. |
| R15 | The affection annoys: noise, a robot that stands up when nobody wants it to. | Quiet hours, the limits of the bond, and decision 1.12 on how much initiative it may take. Most of it is shown with the head, at rest. |
| R16 | The emulator is believed more than it deserves: a green run is taken for a robot that walks. | Its limits are written ([The emulator](#the-emulator)); its numbers are called estimates until gates B and C have compared them with the real parts; what differs goes back into its parameters. |
| R17 | The two floors of the emulator disagree, and nobody knows which one is right. | A generated page puts them side by side on the same scenarios (task 2.6). Gate A is read on the physics engine; the daily work runs on the quasi-static floor. |
| R18 | The emulator becomes the project: weeks on the replay, no robot. | The site follows bro's pattern instead of inventing one; the tasks of the emulator have done-checks like the others; the first purchase needs only gate A. |

## Checks against the sources

One round, on 2026-12-20. The addresses of the sources and the date of each reading are in the [hardware page](../hardware.md). Here is what the round did to the design.

**Confirmed.**

- The servo's bus is one wire, half-duplex, at 1 Mbit/s by default, with numbers from 0 to 253, and the maker's library has one command that writes to all servos and one that reads from all. [D1](#d1-one-controller) holds on paper.
- The servo reports position, speed, load, voltage, temperature and current. [D8](#d8-the-floor-is-felt-through-the-feet) can be tried.
- The 12 V variant has a rated torque of 10 kg·cm, and the servo switches its torque off above 70 °C. The thresholds of the gates come from these two numbers.
- The ESP32-S3 has three serial ports: two buses and one to spare.
- A ready-made adapter for this bus exists, with a tri-state buffer and an input for an external microcontroller. [D5](#d5-no-custom-board) holds.

**Changed the design.**

- The servo costs 27.78 € in a shop in the EU, not the 20 € or so of the chat. The total moved up to the ceiling ([R12](#risks)).
- A servo with the torque off still draws about 30 mA. The power of the servos is cut at rest ([D3](#d3-rest-is-the-normal-state)).
- The usual Arduino library for the servo is under the GPL-3.0. The firmware has its own driver ([D11](#d11-the-driver-of-the-servo-bus-is-ours)).
- The power input of the bus adapter is marked 6 A at most. The legs take their power from the leg hub ([D4](#d4-faults-are-contained-by-fuses-and-by-two-buses)).
- No ready-made 3S Li-ion pack with a verified rating of 15 A was found with a price in the EU. The battery is chosen in phase 6, with the measured power in hand, and decision 1.6 says so.

**In conflict, kept open.**

- The weight of the servo: 55 g for the maker, 69 to 70 g for the reseller. The mass budget uses 70 g.
- The voltage range of the 12 V variant ([R13](#risks)).
- The weight of one of the cameras: 193 g or about 100 g. The budget uses 300 g for the head.

**Not found.**

- A maker's datasheet with the currents and the speed of the 12 V variant. The stall torque and the rated torque are in the maker's sheet; the stall current of 2.7 A, the no-load current and the speed come from the reseller's pages. The power estimates rest on them, and gate B measures the current.
- Whether the servo's data line accepts 3.3 V logic. A shop page says that anything above 2 V is a high level; one forum post reports lost answers with an ESP32 until a level shifter was added. The adapter stands between the two, and task 5.2 counts the failed packets.
- A drawing of the servo's second shaft. The datasheet calls the servo "dual-axis" and the leg brackets count on it; the first servo that arrives is checked against the CAD before anything is printed (task 4.2).
- An official document of the servo's memory table. The addresses come from the source of the maker's library.
- The time a servo waits before it answers ([Time on the bus](#time-on-the-bus)).
- Any report, good or bad, of this servo overheating in a walking robot. One forum post tells of three of them destroyed in a robot arm by repeated stalls: it is one more reason for gate B and for the torque limits.
- The leg lengths of comparable robots. The starting geometry is a guess.
- The measured power of either camera, and the input voltage of one of the two.
- Added on 2026-12-20 with the emulator, and not read yet: whether Espressif's version of QEMU runs an image for the ESP32-S3 with its serial ports connected to a program on the PC. Task 2.15 starts with this check.

## Structure of the repository

```text
.
├── README.md                  the home page
├── project.md                 the story of the idea
├── .github/workflows/         the checks and the emulator's runs in CI
├── docs/
│   ├── hardware.md            the parts, the masses, the budget, the three purchases
│   ├── emulation.md           the design of the emulator
│   ├── drawing/               the drawing page of the robot and its generator (task 2.17)
│   ├── img/                   the generated figures
│   ├── measurements/          the pages generated by the gates
│   └── campaign/
│       ├── proposal.md        the idea
│       ├── design.md          this page
│       ├── tasks.md           the plan and its status
│       ├── body-protocol.md   the contract with the server (task 2.8)
│       └── run-json.md        the format of a run of the emulator (task 2.9)
├── params/robot.toml          lengths, limits, masses: written once
├── core/                      C library: kinematics, gaits, posture, states, safety
├── bus/                       C library: the driver of the servo bus
├── body/                      C library: the control loop, the protocol, the watchdogs
├── emu/                       the emulator: fake servos, buses and floor, scenarios, runs
│   └── site/                  the report site and the replay
├── sim/                       the second floor of the emulator: the MuJoCo model
├── client/                    Python package and the command brodyctl
├── heart/                     the bond: events in, wishes out
├── mech/                      the printed parts as CadQuery code
├── tools/                     bench tools for the servos, the generator of the parameters, the checks
├── third_party/               code of others, copied without changes, each with its license
└── firmware/                  the ESP-IDF project of the body controller
```

Each folder is created by its task. Today the documents, the first values of the parameter file and the drawing exist.

See also: [The idea](proposal.md) · [The plan](tasks.md) · [Hardware](../hardware.md)
