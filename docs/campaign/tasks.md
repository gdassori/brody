[brody](../../README.md) › Campaign › Plan · [Proposal](proposal.md) · [Design](design.md)

# brody campaign: tasks

States: `[ ]` to do · `[x]` done, with the evidence in parentheses after the number · `[~]` withdrawn. A task that is in progress or blocked stays `[ ]` and says so in its text. The task lines keep the fixed format of bro's plan (`- [ ] N.M Title. … Depends: …`).

**Heartbeat**: after every step this file is committed with the tick and the evidence. There is no remote yet ([decision 1.9](#phase-1-the-users-decisions)): until then the heartbeat is a local commit.

**Where the plan lives**: on the branch `plan` until the user has read it; then it becomes `main`. Changes to the plan alone are direct commits; code tasks go through a branch and a pull request, as in [bro](https://github.com/gdassori/bro/blob/main/docs/how-we-work.md).

**Analysis time-box**: this plan was written in one session on 2026-12-20, with one round of checks against the sources ([design](design.md#checks-against-the-sources)). Nothing in it has run yet: no code, no simulation, no hardware.

**The gates**: money is spent in three steps, and each step waits for a measured gate ([design](design.md#the-gates)). Gate A is a simulation, gate B is one leg on the bench, gate C is the whole body walking on a cable. A gate that fails changes the plan before the next purchase.

**Each task says**: *Depends* (what must be done first), *What*, *Done-check* (a command and its expected result, or a measurement with its threshold) and *Out of scope* (what the task must not touch).

---

## Phase 1: the user's decisions

Each is a closed question with a recommended answer. The reasons are in the [design](design.md#the-decisions).

- [ ] 1.1 Number of legs. Options: (a) eight legs with three joints each, 24 servos; (b) six legs, 18 servos: about 170 € and half a kilogram less. **Recommended: (a)**, which is what the user asked for ("un robot ragno a 24 motori"); gate A confirms it in simulation or sends the plan back to (b). With (a) the budget is at the ceiling ([hardware](../hardware.md#budget)).
- [ ] 1.2 The servo. Options: (a) Feetech STS3215, 12 V variant; (b) the same, 7.4 V variant; (c) hobby PWM servos without feedback. **Recommended: (a)**; gate B confirms it on one leg before the other servos are bought.
- [ ] 1.3 Where the gait runs. Options: (a) one ESP32-S3 on the robot, with a C core that the simulator shares; (b) a Raspberry Pi Zero 2 W on the robot, in Python; (c) on the home server, over Wi-Fi. **Recommended: (a).**
- [ ] 1.4 The head. Options: (a) bro has one head and it rides on the body: when the body rests in its place, bro is what it is today; (b) the body gets the second camera and bro keeps one on the shelf, which means that bro must learn to live with two cameras. **Recommended: (a).** Which model it is follows bro's decision 1.16; the mount is an adapter plate for each model.
- [ ] 1.5 3D printing. Options: (a) every part fits in 180 × 180 × 180 mm and prints in PETG, so almost any printer will do; (b) the user names a different bed or material; (c) no printer: the parts are ordered from a printing service, at a higher cost. **Recommended: (a).** The user is also asked which printer is available.
- [ ] 1.6 Battery, needed only from phase 6. Options: (a) a 3S Li-ion pack with its own protection board (BMS); (b) a 3S LiPo pack. **Recommended: (a)**, because the robot lives in a home. The choice is taken at phase 6, with the measured power in hand: the check of the sources found no ready-made pack of type (a) with a verified current rating ([hardware](../hardware.md#power)).
- [ ] 1.7 From the voice to the movement. This is a seam with bro and must be mirrored in bro's plan. Options: (a) a short list of fixed commands (stop, stand, sit, come, turn, follow) recognised by the server before the brain; (b) the brain decides the movements. **Recommended: (a)**: "stop" must not wait for an LLM, and in bro the brain has no tools (bro's decision 1.6).
- [ ] 1.8 Money in steps. The purchases are three ([hardware](../hardware.md#the-three-purchases)): one leg for the bench after gate A (about 160 €), the rest of the body after gate B (about 780 €), battery and sensors after gate C (about 170 €). Options: (a) yes, and each purchase waits for the user's explicit go; (b) buy everything at once. **Recommended: (a).** The user buys; a session never does.
- [ ] 1.9 The repository. Options: (a) GitHub `gdassori/brody`, private until the robot first walks, MIT license, in English as bro; (b) public from the start, as bro; (c) local only. **Recommended: (a).** Nothing is pushed without the user's yes.
- [ ] 1.10 The non-goals of the [proposal](proposal.md#non-goals), the cluster of 32 ESP32 first of all. Options: (a) accepted as written; (b) the user names what must come back in. **Recommended: (a).**
- [ ] 1.11 How brody knows its person. The user asked on 2026-12-20: "brody deve sviluppare affetto, seguirmi". Options: (a) by the face, through bro's vision server: it needs bro's decision 1.20, which is open; (b) by the voice; (c) by something that the person carries, such as a small radio tag that the controller can hear (not checked against the sources); (d) nobody in particular: brody attaches to whoever is there. **Recommended: (a)**, and until bro can do it, "follow me" follows whoever said it.
- [ ] 1.12 How much initiative brody may take ([the bond](design.md#the-bond)). Options: (a) the head and the gestures only: the body walks only when it is asked; (b) at the top level of the bond it may also stand up, follow its person and come near by itself, inside the limits of the design and outside the quiet hours that the user sets. **Recommended: (b)**, which is what "seguirmi" asks for. The user is also asked for the quiet hours.

## Phase 2: core and simulation (no hardware, no money)

- [ ] 2.1 Repository skeleton and one command that checks everything. Depends: 1.3, 1.9.
  - What: the folders of the [design](design.md#structure-of-the-repository) (`params/`, `core/`, `sim/`, `client/`, `mech/`, `tools/`, `firmware/`), a top-level `Makefile`, a pinned Python environment, and the CI workflow that runs the same command.
  - Done-check: on a clean clone `make check` ends with exit code 0 and prints `brody: all checks passed`; when the repository is on GitHub the workflow is green on the pull request.
  - Out of scope: any robot logic.
- [ ] 2.2 One parameter file. Depends: 2.1.
  - What: `params/robot.toml` is the only place where leg lengths, joint limits, mounting angles, masses and servo limits are written. `tools/gen_params.py` generates from it the C header of the core and the model of the simulator.
  - Done-check: `make params && git diff --exit-code` shows nothing to regenerate; `python tools/gen_params.py --check` exits 0; a test changes one length in a temporary copy and sees it in both generated files.
  - Out of scope: choosing the final lengths (task 2.7).
- [ ] 2.3 Leg kinematics in the core. Depends: 2.2.
  - What: forward and inverse kinematics of a leg with three joints, with joint limits, in portable C without input or output.
  - Done-check: `make -C core test` prints `ik_roundtrip: PASS`, with a maximum error below 0.05 mm on a grid of at least 10,000 reachable points; every unreachable point gives an error code and never a NaN.
  - Out of scope: gaits, timing.
- [ ] 2.4 Posture, standing up and sitting down. Depends: 2.3.
  - What: body height and attitude (roll, pitch, yaw) as foot positions; the two sequences that take the robot from the belly to standing and back; the state machine `rest → standing up → standing → walking → sitting down → rest`, plus `fault`.
  - Done-check: `make -C core test` prints `posture: PASS` and `states: PASS`: every transition of the table in the design is tested, no joint leaves its limits in any sequence, and both sequences start and end with the belly on the floor and the torque off.
  - Out of scope: reactions to sensors.
- [ ] 2.5 Gaits. Depends: 2.4.
  - What: from a velocity command (forward, sideways, turn) the core produces foot trajectories for two gaits: tetrapod (four legs on the floor) and wave (six or more on the floor).
  - Done-check: `make -C core test` prints `gait: PASS`: at every instant the tetrapod has at least four feet on the floor and the wave at least six; the centre of mass stays inside the support polygon with the margin of gate A at every speed up to the maximum; with a zero command the feet do not move.
  - Out of scope: uneven ground, recovery from a push.
- [ ] 2.6 The simulator. Depends: 2.5.
  - What: a MuJoCo model generated from the parameter file, with servos modelled with the torque and speed limits of the [hardware page](../hardware.md#the-servo); the core runs unchanged inside it. `sim/run.py` runs a scenario and writes a `run.json` with distance, drift, torque of each joint (peak and RMS), estimated current and power, and stability margin.
  - Done-check: `python sim/run.py --scenario walk_2m --check` and `--scenario stand_sit --check` exit 0 without a display; the same seed gives the same `run.json`.
  - Out of scope: tuning the robot to pass gate A (task 2.7).
- [ ] 2.7 **Gate A**: the robot in numbers. Depends: 2.6, 3.4.
  - What: leg lengths, stance and gait timing are tuned in simulation, with the real masses from task 3.4, until the thresholds of [gate A](design.md#the-gates) hold. The result is written in `docs/measurements/gate-a.md`, generated from `run.json`. If the thresholds cannot be met with eight legs and this servo, the page says so and decisions 1.1 and 1.2 are reopened.
  - Done-check: `make gate-a` exits 0 and regenerates `docs/measurements/gate-a.md` without differences.
  - Out of scope: buying anything.
- [ ] 2.8 The body protocol, with a simulated body. Depends: 2.6.
  - What: the written contract `docs/campaign/body-protocol.md` (messages, units, timing, watchdogs, versions) from the draft in the [design](design.md#the-body-protocol); the simulator answers to it as the real body will; the Python package `client/` with the command `brodyctl`.
  - Done-check: `brodyctl --sim stand`, `brodyctl --sim walk 0.05 0 0 --for 5` and `brodyctl --sim sit` each exit 0 and the telemetry shows the expected states; `pytest client/tests` passes, with these cases: no velocity command for 0.5 s stops the walk, a lost connection for 5 s makes the body sit down, a message of an unknown version is refused with an error.
  - Out of scope: anything in bro's repository.

## Phase 3: mechanics in code (no hardware, no money)

- [ ] 3.1 One leg in CadQuery. Depends: 2.2, 1.5.
  - What: the printed parts of a leg (coxa bracket, femur, tibia, foot) as Python code that reads the parameter file and the servo's dimensions; export to STL and STEP.
  - Done-check: `make mech` writes the files in `mech/out/`; `python mech/check.py` exits 0: every part is one closed solid, fits the bed of decision 1.5 and has its mass in `mech/report.json`.
  - Out of scope: the body.
- [ ] 3.2 The body. Depends: 3.1.
  - What: the two plates with the eight leg mounts, the bays for the leg hub, the controller and the battery, the plate for the head with one adapter for each camera model, the place and the connector for a payload.
  - Done-check: as 3.1, for the body parts; the report lists the assembly's centre of mass, and it lies within 10 mm of the centre of the leg mounts in the horizontal plane with the head mounted.
  - Out of scope: covers and looks.
- [ ] 3.3 Legs do not hit each other. Depends: 3.2, 2.5.
  - What: a check that sweeps the gaits of task 2.5 over the geometry of the parts.
  - Done-check: `python mech/collide.py --gaits tetrapod,wave` exits 0: no leg touches another leg or the body, with a clearance of at least 5 mm, in both gaits at the maximum stride and in the standing up and sitting down sequences.
  - Out of scope: changing the gaits; if the check fails the geometry or the stride limit changes, and the reason is written in the design.
- [ ] 3.4 The mass budget closes. Depends: 3.2.
  - What: the masses of the printed parts from the CAD and those of the bought parts from the [hardware page](../hardware.md#mass-budget) are summed and written back into the parameter file, so that the simulator uses the real ones.
  - Done-check: `make mass-budget` exits 0: the total is within the budget of the [design](design.md#the-robot-in-numbers) and equals the mass of the simulator's model to within 1 %.
  - Out of scope: weighing real parts (phases 4 and 5 correct the numbers).

## Phase 4: one leg on the bench (first purchase; blocked until gate A, the go of 1.8 and the delivery)

- [ ] 4.1 The bench tool for the servos. Depends: 2.1; the hardware waits for the delivery.
  - What: `tools/servo.py` with `scan`, `set-id`, `center`, `read` and `limits`, over the USB adapter, built on the maker's Python library (MIT); a page with the procedure to give each servo its number before it is mounted. It can be written and tested against a fake bus before the servos arrive.
  - Done-check: before the delivery, `pytest tools/tests` passes against the fake bus; after it, `tools/servo.py scan` lists three servos with numbers 1, 2 and 3 and prints voltage and temperature for each.
  - Out of scope: the firmware.
- [ ] 4.2 Print and assemble one leg. Depends: 3.1, 4.1, delivery.
  - What: the user prints the parts and assembles the leg on a stand, with a guide with photos; the zero of each joint is calibrated and stored.
  - Done-check: `tools/servo.py center` puts the leg in the reference pose of the drawing; the three angles measured against the printed template are within 2°. The photo goes in the tick.
  - Out of scope: any change to the parts; defects are registered for 4.5.
- [ ] 4.3 The core moves the real leg. Depends: 4.2, 2.5.
  - What: a host program links the same core as the simulator and drives the leg through the USB adapter; the foot draws the stance and swing trajectory of the gait in the air.
  - Done-check: `python tools/bench_leg.py --trace --check` exits 0: over 100 cycles the position read from each servo stays within 3° of the command, and no packet is lost.
  - Out of scope: load.
- [ ] 4.4 **Gate B**: one leg under load. Depends: 4.3.
  - What: the leg pushes on a scale with its share of the robot's weight and repeats the walking cycle for ten minutes; temperature, current, voltage and load of the three servos are logged; the contact with the floor is detected from the load reading alone. The log and the chart go in `docs/measurements/gate-b.md`, next to the values that the simulator predicted.
  - Done-check: `python tools/bench_leg.py --load --minutes 10 --check` exits 0 against the thresholds of [gate B](design.md#the-gates). If it fails, the page says which threshold, and decisions 1.1 and 1.2 are reopened before any other purchase.
  - Out of scope: the second purchase.
- [ ] 4.5 What the bench taught. Depends: 4.4.
  - What: the measured masses, currents and play go back into the parameter file and the simulator; the defects of the printed parts are fixed in the CAD; gate A is run again with the corrected model.
  - Done-check: `make gate-a` still exits 0 with the corrected parameters; `docs/measurements/gate-b.md` lists each correction with the value before and after.
  - Out of scope: new features.
- [ ] 4.6 How loud is a leg. Depends: 4.3.
  - What: the walking leg is recorded at 30 cm with a phone and, when bro has one, with the camera's microphone; the level is compared with the silent room.
  - Done-check: `docs/measurements/noise.md` has the two levels in dB(A) and the recordings; if bro's wake word spike exists, it also has the recall of the wake word with and without the leg moving.
  - Out of scope: deciding the listening rule (task 7.3).

## Phase 5: the body walks on a cable (second purchase; blocked until gate B and the go of 1.8)

- [ ] 5.1 Firmware skeleton. Depends: 2.5, 1.3. It does not wait for the hardware.
  - What: an ESP-IDF project for the ESP32-S3 that links the core, joins the Wi-Fi, speaks the body protocol and can be updated over the air. It is built in CI.
  - Done-check: `make -C firmware build` produces the image; the CI job is green; the core's tests are the same files that task 2.3 to 2.5 run on the host.
  - Out of scope: the servo bus.
- [ ] 5.2 The servo buses on the controller. Depends: 5.1, 4.1, delivery of the controller.
  - What: the driver for the two half-duplex buses, written for this project ([design D11](design.md#d11-the-driver-of-the-servo-bus-is-ours)), with one write and one read of all servos in each cycle of the control loop.
  - Done-check: with at least three servos on each bus, ten minutes of `brodyctl telemetry --stats` show a loop of 50 Hz with jitter below 2 ms and fewer than one failed packet in a thousand.
  - Out of scope: walking.
- [ ] 5.3 The leg hub. Depends: 4.4.
  - What: the hand-wired board that brings power and data to the eight legs, with one fuse for each leg, the main fuse, the main switch and the switch that the controller uses to cut the servos' power at rest ([hardware](../hardware.md#the-leg-hub)).
  - Done-check: with a dummy load that draws more than the rating on one port, that port's fuse opens and the voltage on the other seven stays within 0.3 V; with the servo switch open the current on the servo side is zero and the 5 V of the head stays on; the tests and their readings are in `docs/measurements/leg-hub.md`.
  - Out of scope: a printed circuit board.
- [ ] 5.4 Eight legs. Depends: 4.5, 5.3, delivery.
  - What: print, number, assemble and calibrate; the body lies on a stand with the feet in the air.
  - Done-check: `brodyctl status` lists 24 servos, each with its leg and joint; `brodyctl selftest` moves each joint by 10° and back and prints `24/24 ok`.
  - Out of scope: touching the floor.
- [ ] 5.5 Standing up and sitting down. Depends: 5.2, 5.4.
  - What: on the cable of the bench power supply, with a hand ready on the switch.
  - Done-check: ten cycles of `brodyctl stand` and `brodyctl sit` in a row without a fault; the video is in the tick.
  - Out of scope: walking.
- [ ] 5.6 **Gate C**: walking on the cable. Depends: 5.5.
  - What: the same scenarios as the simulator, on the floor, and ten minutes of walking with the logs of temperature and power. The page `docs/measurements/gate-c.md` puts the real run next to the simulated one.
  - Done-check: `brodyctl run walk_2m --check` and `brodyctl run turn_360 --check` exit 0 against the thresholds of [gate C](design.md#the-gates); the ten-minute log passes them too.
  - Out of scope: battery, sensors.
- [ ] 5.7 Protections. Depends: 5.6.
  - What: torque limits in the servos; a servo that is too hot or overloaded makes the body sit down; the watchdogs of the protocol; a leg that does not answer is lifted and the body goes on with seven.
  - Done-check: three tests on the real robot, each with its log: the Wi-Fi is switched off while walking and the body stops within 0.5 s and sits within 6 s; one leg's cable is pulled while standing and the body stays up and reports the fault; a foot is blocked by hand and the leg gives way instead of forcing.
  - Out of scope: recovery after a fall.

## Phase 6: battery, sensors and safety (third purchase; blocked until gate C and the go of 1.8)

- [ ] 6.1 Battery and its monitor. Depends: 5.6, 1.6.
  - What: the pack sized on the power measured at gate C, a voltage and current monitor, the low-battery rule (warn, then sit down, then switch the servos off). Before the pack is chosen, the over-voltage setting of the servos is read with the bench tool and compared with the 12.6 V of a full 3S pack ([risk R13](design.md#risks)).
  - Done-check: a full charge gives the walking time and the rest time of the [goals](design.md#measurable-goals), measured and written in `docs/measurements/battery.md`; with the pack at the warning voltage the body sits down by itself.
  - Out of scope: charging by itself.
- [ ] 6.2 Power at rest. Depends: 6.1.
  - What: how the head and the controller stay on while the body rests in its place and the pack is charged: a design note with the measurement, then the wiring.
  - Done-check: with the cable plugged, bro's camera stays on for 24 hours with the servos off, and the pack ends the test charged and at room temperature.
  - Out of scope: contacts on the floor, docking.
- [ ] 6.3 Edges and obstacles. Depends: 5.6.
  - What: distance sensors that look down and forward; the body does not step over an edge and does not walk into a wall.
  - Done-check: ten runs towards the edge of a table and ten towards a wall: in all twenty the body stops before, at the distances of the goals; the runs are logged.
  - Out of scope: going around obstacles.
- [ ] 6.4 Balance. Depends: 5.6.
  - What: an inertial sensor; the body keeps the head level on a slope and switches the torque off if it tips over.
  - Done-check: on a board inclined by 10° the body's attitude stays within 2° of level; turned over by hand, the servos go limp within 0.5 s.
  - Out of scope: walking on slopes.
- [ ] 6.5 The stop. Depends: 5.7.
  - What: a switch on the body that cuts the servos' power, and a `stop` in the protocol that does not depend on the brain.
  - Done-check: the delay from `brodyctl stop` to the feet at rest is below 0.2 s in twenty tries; the switch cuts the servos and leaves the head on.
  - Out of scope: the voice (task 7.2).

## Phase 7: bro gets its body (two repositories; blocked until bro has a flashed camera and its orchestrator)

Tasks 7.2 to 7.4, and 8.3 and 8.4 of the next phase, are work in bro's repository and belong to bro's plan: they are listed here as what brody waits for, and are proposed to bro's plan when decisions 1.7 and 1.11 are taken.

- [ ] 7.1 [brody] The head on the body. Depends: 3.2, 6.1, 1.4, bro's task 4.1.
  - What: the adapter plate for the chosen camera and its 5 V supply from the body.
  - Done-check: the camera stays on and connected for one hour of walking and rest; its supply voltage, logged, never drops below 4.75 V while the legs move.
  - Out of scope: any change inside the camera.
- [ ] 7.2 [bro] The server drives the body. Depends: 2.8, 1.7, bro's orchestrator.
  - What: bro's server uses the `client/` package; the fixed commands of decision 1.7 become calls to the body.
  - Done-check: against the simulated body first, then the real one: the spoken commands stop, stand, sit and turn each produce the expected state in the telemetry.
  - Out of scope: brody's firmware.
- [ ] 7.3 [bro] Listening while moving. Depends: 4.6, 7.2.
  - What: the rule for the microphone when the legs move, chosen on the measurement of task 4.6.
  - Done-check: the recall of the wake word and of "stop" while the body walks is measured and written; "stop" said at 2 m stops the body in at least 9 tries out of 10, or the rule says what replaces the voice.
  - Out of scope: echo cancellation.
- [ ] 7.4 [bro] Following a person. Depends: 7.2, bro's pan/tilt control.
  - What: the body turns to bring the head's pan back to the centre and walks to keep the person at a set distance.
  - Done-check: a person walks 3 m away and to one side; the body ends within 1.5 m of them and facing them, in 4 tries out of 5.
  - Out of scope: finding a person who is not in view.
- [ ] 7.5 [brody] The demonstration. Depends: 7.1 to 7.4.
  - What: the check of the whole campaign, filmed.
  - Done-check: from rest, "come here" makes brody stand up, walk to the person and stop at about 1 m; "sit" makes it lie down and switch the motors off; the film and the telemetry log are in the tick.
  - Out of scope: anything new.

## Phase 8: the bond (brody follows its person and grows attached)

Asked by the user on 2026-12-20 ("brody deve sviluppare affetto, seguirmi"). The design is in [The bond](design.md#the-bond). Tasks 8.1 and 8.2 need no hardware and no bro: they can start as soon as the protocol exists.

- [ ] 8.1 [brody] The body language. Depends: 2.8.
  - What: the gestures of the design (greeting, bow, lean, look up, slow lying down) as sequences of postures in the core, and the message `gesture` in the body protocol.
  - Done-check: `make -C core test` prints `gestures: PASS`: every gesture starts and ends in the standing posture, keeps the stability margin and the torque threshold of gate A in the simulator and leaves no joint outside its limits; `brodyctl --sim gesture greet` exits 0.
  - Out of scope: deciding when a gesture is made.
- [ ] 8.2 [brody] The heart. Depends: 2.8, 1.11, 1.12.
  - What: the module `heart/`: the bond of each person, how it grows and fades, the levels and what each level wishes for; its state in one file; a command that shows it and one that resets it. Pure logic, with no camera and no robot.
  - Done-check: `pytest heart/tests` passes, with the scripted fortnight of goal G14: the person who lives with brody reaches the top level and the visitor stays a stranger; after a simulated month of absence the first has lost one level and not more; the same script gives the same result twice; the state survives a restart.
  - Out of scope: recognising anybody; moving anything.
- [ ] 8.3 [bro] Who is who. Depends: 1.11, bro's decision 1.20.
  - What: bro's server tells the heart who was seen, who spoke and who called, with a name and a confidence; a person is introduced to brody by name.
  - Done-check: goal G16, measured on recordings: of 20 appearances of the person at least 18 are recognised, and of 20 of someone else at most 1 is mistaken for them.
  - Out of scope: the heart's rules.
- [ ] 8.4 [bro] Follow me. Depends: 7.4, 8.3.
  - What: the following of task 7.4, for one person among others, with the distance of the design.
  - Done-check: with two people in the room brody follows its own in 4 tries out of 5, and in no try it comes closer than 0.8 m to a walking person (goals G11 and G15).
  - Out of scope: finding a person who left the room long ago.
- [ ] 8.5 [brody] The gestures on the real body. Depends: 5.6, 8.1.
  - What: each gesture is run on the robot and tuned by eye; the temperatures are logged.
  - Done-check: each gesture is run ten times in a row without a fault; a film of each is in the tick.
  - Out of scope: new gestures.
- [ ] 8.6 [brody] Living together. Depends: 8.2, 7.2.
  - What: the limits of the design in the body driver: the minimum distance, "stay" and "stop", the quiet hours, the battery, the heat. The driver refuses a wish that breaks one and says why.
  - Done-check: `pytest client/tests/test_limits.py` passes against the simulated body, with one case for each limit; in the quiet hours a person at the top level gets the head and no steps.
  - Out of scope: changing the limits; they are decision 1.12.
- [ ] 8.7 The demonstration of the bond. Depends: 8.3 to 8.6, 7.5.
  - What: filmed, with the telemetry and the heart's log.
  - Done-check: brody's person comes home after an absence: brody stands up, greets, follows them to where they sit and lies down near them, facing them; a second person in the room gets a look and nothing else; "stay" holds brody in place when its person leaves.
  - Out of scope: anything new.

## Phase 9: review and closing

- [ ] 9.1 Review of the code against the plan. Depends: 7.5, 8.7.
  - What: a reader who did not write the code reads it against this plan; the findings are numbered with severity and go in the diary.
  - Done-check: the list of findings is in the diary, each closed with its evidence or left to the user.
  - Out of scope: new features.
- [ ] 9.2 Closing. Depends: 9.1.
  - What: what the robot does, what it does not do, what the method got wrong.
  - Done-check: the README says the real state, with the measured numbers in place of the targets.
  - Out of scope: the next campaign.

## Parked ideas

Not in the plan. Each would be a new decision of phase 1.

- A scanner on the payload connector (distance, thermal or radio).
- Touch: feeling a caress or a pat from the load on the legs or from the inertial sensor, as one more thing that makes the bond grow.
- A place where the robot charges by itself.
- A map of the home and "go to the kitchen".
- Six legs as a lighter second body.
- The cluster of 32 ESP32, as a project of its own.

## Diary

Empty. Closed findings and changes of plan go here, with the date and the evidence.
