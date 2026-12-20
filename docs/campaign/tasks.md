[brody](../../README.md) › Campaign › Plan · [Proposal](proposal.md) · [Design](design.md)

# brody campaign: tasks

States: `[ ]` to do · `[x]` done, with the evidence in parentheses after the number · `[~]` withdrawn. A task that is in progress or blocked stays `[ ]` and says so in its text. The task lines keep the fixed format of bro's plan (`- [ ] N.M Title. … Depends: …`).

**Heartbeat**: after every step this file is committed on `main` with the tick and the evidence. The repository is public on GitHub since 2026-12-21 ([decision 1.15](#phase-1-the-users-decisions)); a heartbeat commit is pushed with the user's go. On 2026-12-21 the history of `main` was rewritten once at the user's request; the commit ids in this file are those of the rewritten history.

**Where the plan lives**: on `main`. It was the branch `plan` until 2026-12-21, when the user asked to publish everything. Changes to the plan alone are direct commits; code tasks go through a branch and a pull request, as in [bro](https://github.com/gdassori/bro/blob/main/docs/how-we-work.md). The tasks done before the remote existed (2.1 to 2.5, 2.9 to 2.13, 2.17) were local branches `task/N.M-name`, merged after their independent check.

**Analysis time-box**: this plan was written in one session on 2026-12-20, with one round of checks against the sources ([design](design.md#checks-against-the-sources)). When it was written nothing in it had run: no code, no simulation, no hardware. What has run since is in the evidence of each task.

**Changes to the plan**: 2026-12-20, the same day. At the user's request the emulator became a piece of its own ([design](design.md#the-emulator)): tasks 2.9 to 2.16 are new; tasks 2.1, 2.2, 2.5, 2.6, 2.8, 4.1 and 5.2 changed; the work of phases 2 and 3 starts without waiting for any hardware. More than one controller is allowed ([D1](design.md#d1-one-controller)). Then the user asked for the design before the code: decisions 1.13 to 1.15 and task 2.17 (the drawing page) are new, and no code task starts before 1.13. The user then said "prosegui": 1.13 and 1.14 are answered, 1.15 stays open, and the code of phase 2 starts, locally.

**The gates**: money is spent in three steps, and each step waits for a measured gate ([design](design.md#the-gates)). Gate A is a simulation, gate B is one leg on the bench, gate C is the whole body walking on a cable. A gate that fails changes the plan before the next purchase.

**Each task says**: *Depends* (what must be done first), *What*, *Done-check* (a command and its expected result, or a measurement with its threshold) and *Out of scope* (what the task must not touch).

---

## Phase 1: the user's decisions

Each is a closed question with a recommended answer. The reasons are in the [design](design.md#the-decisions). The first twelve were answered on 2026-12-20 with one "ok" to the list of the recommended answers ([the user's words](design.md#the-users-words)). A decision is reopened by saying its number.

- [x] 1.1 (2026-12-20, the user: "ok": the recommended answer) Number of legs. Options: (a) eight legs with three joints each, 24 servos; (b) six legs, 18 servos: about 170 € and half a kilogram less. **Recommended: (a)**, which is what the user asked for ("un robot ragno a 24 motori"); gate A confirms it in simulation or sends the plan back to (b). With (a) the budget is at the ceiling ([hardware](../hardware.md#budget)).
- [x] 1.2 (2026-12-20, the user: "ok": the recommended answer) The servo. Options: (a) Feetech STS3215, 12 V variant; (b) the same, 7.4 V variant; (c) hobby PWM servos without feedback. **Recommended: (a)**; gate B confirms it on one leg before the other servos are bought.
- [x] 1.3 (2026-12-20, the user: "ok": the recommended answer; and "se necessario usiamo anche 2 o piu' ESP32": more than one controller is allowed when a measurement asks for it) Where the gait runs. Options: (a) one ESP32-S3 on the robot, with a C core that the simulator shares; (b) a Raspberry Pi Zero 2 W on the robot, in Python; (c) on the home server, over Wi-Fi. **Recommended: (a).**
- [x] 1.4 (2026-12-20, the user: "ok": the recommended answer) The head. Options: (a) bro has one head and it rides on the body: when the body rests in its place, bro is what it is today; (b) the body gets the second camera and bro keeps one on the shelf, which means that bro must learn to live with two cameras. **Recommended: (a).** Which model it is follows bro's decision 1.16; the mount is an adapter plate for each model.
- [x] 1.5 (2026-12-20, the user: "ok": the recommended answer; which printer is available is still to be said) 3D printing. Options: (a) every part fits in 180 × 180 × 180 mm and prints in PETG, so almost any printer will do; (b) the user names a different bed or material; (c) no printer: the parts are ordered from a printing service, at a higher cost. **Recommended: (a).** The user is also asked which printer is available.
- [x] 1.6 (2026-12-20, the user: "ok": the recommended answer) Battery, needed only from phase 6. Options: (a) a 3S Li-ion pack with its own protection board (BMS); (b) a 3S LiPo pack. **Recommended: (a)**, because the robot lives in a home. The choice is taken at phase 6, with the measured power in hand: the check of the sources found no ready-made pack of type (a) with a verified current rating ([hardware](../hardware.md#power)).
- [x] 1.7 (2026-12-20, the user: "ok": the recommended answer) From the voice to the movement. This is a seam with bro and must be mirrored in bro's plan. Options: (a) a short list of fixed commands (stop, stand, sit, come, turn, follow) recognised by the server before the brain; (b) the brain decides the movements. **Recommended: (a)**: "stop" must not wait for an LLM, and in bro the brain has no tools (bro's decision 1.6).
- [x] 1.8 (2026-12-20, the user: "ok": the recommended answer) Money in steps. The purchases are three ([hardware](../hardware.md#the-three-purchases)): one leg for the bench after gate A (about 160 €), the rest of the body after gate B (about 780 €), battery and sensors after gate C (about 170 €). Options: (a) yes, and each purchase waits for the user's explicit go; (b) buy everything at once. **Recommended: (a).** The user buys; a session never does.
- [x] 1.9 (2026-12-20, the user: "ok": the recommended answer; the repository on GitHub is created and the first push is made only on the user's explicit yes) The repository. Options: (a) GitHub `gdassori/brody`, private until the robot first walks, MIT license, in English as bro; (b) public from the start, as bro; (c) local only. **Recommended: (a).** Nothing is pushed without the user's yes.
- [x] 1.10 (2026-12-20, the user: "ok": the recommended answer) The non-goals of the [proposal](proposal.md#non-goals), the cluster of 32 ESP32 first of all. Options: (a) accepted as written; (b) the user names what must come back in. **Recommended: (a).**
- [x] 1.11 (2026-12-20, the user: "ok": the recommended answer) How brody knows its person. The user asked on 2026-12-20: "brody deve sviluppare affetto, seguirmi". Options: (a) by the face, through bro's vision server: it needs bro's decision 1.20, which is open; (b) by the voice; (c) by something that the person carries, such as a small radio tag that the controller can hear (not checked against the sources); (d) nobody in particular: brody attaches to whoever is there. **Recommended: (a)**, and until bro can do it, "follow me" follows whoever said it.
- [x] 1.12 (2026-12-20, the user: "ok": the recommended answer; the quiet hours are still to be said) How much initiative brody may take ([the bond](design.md#the-bond)). Options: (a) the head and the gestures only: the body walks only when it is asked; (b) at the top level of the bond it may also stand up, follow its person and come near by itself, inside the limits of the design and outside the quiet hours that the user sets. **Recommended: (b)**, which is what "seguirmi" asks for. The user is also asked for the quiet hours.
- [x] 1.13 (2026-12-20, the user: "prosegui", after the design of the emulator was explained: read as (a)) The design before the code. The user asked on 2026-12-20: "prima di fare il codice facciamo il design". The design of the emulator is the [emulation page](../emulation.md); the robot is drawn in the [drawing page](../drawing/index.html), with the starting values of `params/robot.toml`. Options: (a) both are accepted as written, and the code of phase 2 starts; (b) the user names what changes first. **Recommended: (a).** The choices inside them that are most worth a look: the code of the robot built for the PC first and QEMU later, the quasi-static floor first and the physics engine second, positions and not angles in the trace, the size of the body and the place of the parts in the drawing.
- [x] 1.14 (2026-12-20, the user: "prosegui", after the four views were named in the explanation: read as (a); the planes are redrawn if other ones were meant) The planes of the views. The user asked for "rendering 2d in diversi piani di prospettiva". Options: (a) from above, from the side, from the front and one oblique view, the two vertical planes turning with the heading of the body, as in the [sketch](../emulation.md#the-views); (b) the user names other planes. **Recommended: (a).**
- [x] 1.15 (2026-12-21, the user: "pubblica tutto su github, chiamalo brody, e fai un workflow per le github pages": read as (a), public, with the name `brody`; done on 2026-12-21) Who can see the repository, reopened by the emulator (it replaces the first half of 1.9). The history of the runs of CI is a site, and bro serves its own from GitHub Pages of a public repository. Options: (a) public from the start, as bro: the history is a site on the web and the minutes of CI are not counted; (b) private until the robot first walks: the runs of CI are replayed only on the PC with `make replay`, there is no site on the web, and CI has the monthly minutes of a private repository (the limits of the plan are to be checked). **Recommended: (a)**, because "replay run da CI tipo 'bro'" then works as in bro. Nothing is created or pushed without the user's explicit yes.
- [ ] 1.16 Feet that feel the floor by air pressure. The user asked on 2026-12-21: "sensori di pressione pneumatici sulle estremita' ?", "8x Hx710B ?", then "8 mini palloncini di gomma rigida, collegati a un tubo" and "e ogni tubo al suo sensore": one small bulb of stiff rubber for each foot, each with its own hose and its own sensor. Today the floor is felt through the load of the servos ([D8](design.md#d8-the-floor-is-felt-through-the-servos)), a claim until gate B. The idea: each foot ends in a small hollow bulb of stiff rubber, which springs back by itself when the foot is in the air and also grips the floor; a thin hose carries its air to a pressure sensor module on the body (a 40 kPa bridge sensor read by an HX710B converter), so no wire crosses a joint and the controller reads a force for each foot. Options: (a) the emulator gets the eight sensors now (its floor already computes the force of each foot), two modules are added to the first purchase, and gate B compares them with the load of the servos on the real leg: the eight feet are decided on that measurement; (b) eight sensors in the design from the start, with the hoses in the drawing and in the parts of phase 3; (c) not now: it stays the fallback if gate B fails, in place of the switch. Recommended: (a): it costs a few euro and changes no leg before a measurement says it is worth it. Checked on 2026-12-21 against the [datasheet of the converter](https://components101.com/sites/default/files/component_datasheet/hx710b_datasheet.pdf) and a [seller's page of the module](https://aws.robu.in/product/hx710b-air-pressure-0-40kpa-sensor-module-with-straight-header): the converter gives 10 samples a second after power-up and 40 when each reading is clocked with 27 pulses (one new value every 25 ms, against a control period of 20 ms); the module measures 0 to 40 kPa above the air around it, runs on 3.3 to 5 V and takes a hose of 2.5 mm, so the 4 x 2 mm hose of the legs needs a short soft sleeve at the sensor. From memory, not found in the sources read: the converter goes to sleep if its clock line stays high for more than about 60 µs, so the reading must not be interrupted; with one shared clock the eight modules take nine pins. Also not checked: the price, and the size of the tip that keeps the pressure inside the range of the sensor. Where the bulbs come from is open too; the user, the same day: "sara' dura trovare 8 palloncini adatti, sufficientemente duri, di gomma spessa". The user then named what they have in mind: "pensavo piu' a micro perette", the very small rubber squeeze bulbs, such as the ones of Pasteur pipettes (about 2 ml). They are the first candidate for the two test feet, not measured yet; behind them, the silicone caps that close a vacuum hose, or the end of a thick silicone hose closed and folded under the foot; if one of them measures well, the eight are cast in silicone in a printed mould, so that they are equal and have the shape the leg needs. The hose, in the user's words: "con tubo rilsan passante nelle gambe del ragno": a polyamide pneumatic hose that runs inside the legs. It is half rigid, which keeps the signal clean in the straight runs inside the femur and the tibia, where the printed parts of phase 3 get a channel for it; at the three joints it may kink when the leg folds at rest and it works as a spring against the servo, so a short piece of soft silicone hose with some slack is foreseen at each joint. To be measured on the test leg: the torque that the hose adds to a joint, and whether it kinks with the leg folded. Not checked: the smallest bend radius of the 4 x 2 mm hose. How soft, in the user's words: "devono essere sufficientemente morbide". The softness sets the size: in a soft sealed bulb the air carries the load, so the pressure is the force divided by the area that touches the floor, and the 40 kPa of the sensor are 4 N for each square centimetre. The body weighs 33.9 N: 8.5 N a foot on four feet, and peaks estimated at twice that ask for about 4 square centimetres, a bulb of 25 to 30 mm (the 5 to 10 ml sizes), not the 2 ml one. A bulb too soft or too small reaches the end of the scale and tells only that the foot touches; one too hard carries the load in its wall and gives less signal. An assortment of 2, 5 and 10 ml goes on the test leg and the measurement chooses; the peak load of a foot is an estimate until then.

## Phase 2: core and emulator (no hardware, no money)

No code task of this phase starts before decision 1.13. Order of work: 2.1 first. Then two tracks that do not touch each other: the site (2.9, 2.13) and the body (2.2, 2.3, 2.4, 2.10, 2.11, 2.12). Then walking (2.5), the protocol (2.8), CI (2.14), the live emulator (2.16), the second floor and gate A (2.6, 2.7). Task 2.15 waits for the firmware skeleton (5.1), which does not wait for the hardware.

- [x] 2.1 (f1ed70d, c10d646, merged in 67e55bb; 2026-12-20: on a clean clone of the branch `make check` exits 0 and its last line is `brody: all checks passed`, run by the builder and again by the session; a C test made to fail and a broken link each give exit 2 without that line, and the builder saw the same for a `malloc` in `core/src` and for a changed byte of the drawing; the workflow `check.yml` has never run, there is no remote; the allow list of the symbol guard is tried on x86 Linux only) Repository skeleton and one command that checks everything. Depends: 1.3, 1.9, 1.13.
  - What: the folders of the [design](design.md#structure-of-the-repository) (`params/`, `core/`, `bus/`, `body/`, `emu/`, `sim/`, `client/`, `mech/`, `tools/`, `firmware/`), a top-level `Makefile`, a pinned Python environment, and the CI workflow that runs the same command.
  - Done-check: on a clean clone `make check` ends with exit code 0 and prints `brody: all checks passed`; when the repository is on GitHub the workflow is green on the pull request.
  - Out of scope: any robot logic.
- [x] 2.2 (ecf8e9f, merged; 2026-12-20: on a clean clone `make check` is green with `gen_params.py --check` inside it, and `make params && git diff --exit-code` shows nothing, run by the builder and again by the session; a length changed without regenerating makes `make check` fail with `gen_params: stale or missing`; the masses of the parameter file sum to the 3,460 g of the hardware page, held by a test; the thermal constants and the winding resistance are estimates, marked so; the header was not built for the chip) One parameter file. Depends: 2.1.
  - What: `params/robot.toml` is the only place where leg lengths, joint limits, mounting angles, masses and servo limits are written. `tools/gen_params.py` generates from it the C header of the core and the model that the emulator loads.
  - Done-check: `make params && git diff --exit-code` shows nothing to regenerate; `python tools/gen_params.py --check` exits 0; a test changes one length in a temporary copy and sees it in both generated files.
  - Out of scope: choosing the final lengths (task 2.7).
- [x] 2.3 (2d17c2a, merged; 2026-12-20: `make -C core test` prints `ik_roundtrip: PASS (45360 points, largest error 0.00026 mm)` under the sanitizers and `make check` is green on a clean clone, run by the builder and again by the session; with one sign flipped in `kin.c` the test fails; the core agrees with the drawing within 0.01 mm on the standing and the rest pose of the 8 legs; not built for the chip; the signs of the servos are all +1 until the first assembly) Leg kinematics in the core. Depends: 2.2.
  - What: forward and inverse kinematics of a leg with three joints, with joint limits, in portable C without input or output.
  - Done-check: `make -C core test` prints `ik_roundtrip: PASS`, with a maximum error below 0.05 mm on a grid of at least 10,000 reachable points; every unreachable point gives an error code and never a NaN.
  - Out of scope: gaits, timing.
- [x] 2.4 (8c4c96d, 25d68e0, merged; 2026-12-20: `make -C core test` prints `posture: PASS` and `states: PASS` under the sanitizers and `make check` is green on a clean clone, run by the builder and again by the session; a transition sent to the wrong state makes `states` fail, a foot moved on the floor makes `posture` fail; standing up takes 5.2 s and sitting down 5.5 s, the largest step of a goal is half of what the servo can do in one period; the times and the heights of the sequences are choices, in the parameter file; the rules for what the table of the transitions leaves open are in `core/README.md`; the servo of the test is perfect: it is where its goal is; not built for the chip) Posture, standing up and sitting down. Depends: 2.3.
  - What: body height and attitude (roll, pitch, yaw) as foot positions; the two sequences that take the robot from the belly to standing and back; the state machine `rest → standing up → standing → walking → sitting down → rest`, plus `fault`.
  - Done-check: `make -C core test` prints `posture: PASS` and `states: PASS`: every transition of the table in the design is tested, no joint leaves its limits in any sequence, and both sequences start and end with the belly on the floor and the torque off.
  - Out of scope: reactions to sensors.
- [x] 2.5 (b38971e, 221cc5f, 3282933, merged; 2026-12-21; in two halves, each with its evidence here) Gaits. Depends: 2.4, 2.12. The core half is done before 2.12, which it does not need: b38971e, merged on 2026-12-20; `make -C core test` prints `gait: PASS` under the sanitizers and `make check` is green on a clean clone, run by the builder and again by the session; the tetrapod never has fewer than 4 feet on the floor and the wave never fewer than 6, the smallest margin of the centre of mass is 55 mm against the 20 of gate A, no foot on the floor slips more than 0.05 mm, a quick stop has every foot down within 0.18 s; with the turn half integrated the test fails on a slip of 0.14 mm; the tetrapod walks at 72 mm/s (2 m in 28.5 s) and turns 360 degrees in 23 s; finding F4 below. The emulator half: done, merged on 2026-12-21, with no change to the C code: on a clean clone `python emu/run.py --scenario walk_2m --check` exits 0 (the body covers 2.059 m, no tips event, drift 0.0 cm, the 2 m in 28.9 s, the largest scrub 0.98 mm, the smallest margin 66.7 mm) and `--scenario turn_360 --check` exits 0 (360 degrees in 23.4 s, the centre does not move), and `make check` is green with `gait: PASS` and both runs in the site, run by the builder and again by the session, which also looked at the replay at the middle of the walk: four feet down, four in the air, the body level; a walk stopped after 1 m makes the scenario exit 1; a group of legs held in the air twice as long is seen only by the checks of distance and time, not by those of stability (seen by the builder); the loads for gate A are reported and not judged here: femur 15 % RMS and 31 % peak of the stall torque, mean power 51 W; the floor gives no load to the coxa servos, so their numbers wait for the second floor; one seed only.
  - What: from a velocity command (forward, sideways, turn) the core produces foot trajectories for two gaits: tetrapod (four legs on the floor) and wave (six or more on the floor).
  - Done-check: `make -C core test` prints `gait: PASS`: at every instant the tetrapod has at least four feet on the floor and the wave at least six; the centre of mass stays inside the support polygon with the margin of gate A at every speed up to the maximum; with a zero command the feet do not move. In the emulator, `python emu/run.py --scenario walk_2m --check` exits 0: the body covers 2 m, and the run has no event of a body that tips.
  - Out of scope: uneven ground, recovery from a push.
- [ ] 2.6 The second floor: a physics engine. Depends: 2.5.
  - What: a MuJoCo model generated from the parameter file becomes the emulator's second floor, behind the same interface as the first. The fake servos take their load from it, with the torque and speed limits of the [hardware page](../hardware.md#the-servo); the core and the driver run unchanged; the run is written in the same format, with distance, drift, torque of each joint (peak and RMS), estimated current and power, and stability margin. A generated page, `docs/measurements/floors.md`, puts the two floors side by side on the same scenarios.
  - Done-check: `python emu/run.py --scenario walk_2m --floor mujoco --check` and `--scenario stand_sit --floor mujoco --check` exit 0 without a display; the same seed gives the same `run.json`; `make floors` regenerates the comparison page without differences.
  - Out of scope: tuning the robot to pass gate A (task 2.7).
- [ ] 2.7 **Gate A**: the robot in numbers. Depends: 2.6, 3.4.
  - What: leg lengths, stance and gait timing are tuned in the emulator, on its second floor, with the real masses from task 3.4, until the thresholds of [gate A](design.md#the-gates) hold. The result is written in `docs/measurements/gate-a.md`, generated from `run.json`. If the thresholds cannot be met with eight legs and this servo, the page says so and decisions 1.1 and 1.2 are reopened.
  - Done-check: `make gate-a` exits 0 and regenerates `docs/measurements/gate-a.md` without differences.
  - Out of scope: buying anything.
- [ ] 2.8 The body protocol, with the emulated body. Depends: 2.5.
  - What: the written contract `docs/campaign/body-protocol.md` (messages, units, timing, watchdogs, versions) from the draft in the [design](design.md#the-body-protocol); the emulator answers to it as the real body will; the Python package `client/` with the command `brodyctl`.
  - Done-check: `brodyctl --emu stand`, `brodyctl --emu walk 0.05 0 0 --for 5` and `brodyctl --emu sit` each exit 0 and the telemetry shows the expected states; `pytest client/tests` passes, with these cases: no velocity command for 0.5 s stops the walk, a lost connection for 5 s makes the body sit down, a message of an unknown version is refused with an error.
  - Out of scope: anything in bro's repository.
- [x] 2.9 (a2700f1, merged; 2026-12-20: on a clean clone the fixture `walk` passes `emu/check-run-json.py` with exit 0, `pytest emu/tests/test_contract.py` passes and `make check` is green, run by the builder and again by the session; a run damaged by hand in three places is refused with exit 1 and the three fields named; `--same` accepts two runs of one seed and names the fields that differ between two seeds; a minute of walking is 0.51 MB of trace, with the changes between frames and not the positions in most fields; no emulator and no site have read the format yet) The format of a run. Depends: 2.1.
  - What: the contract `docs/campaign/run-json.md`, with a schema number, on the pattern of [bro's](https://github.com/gdassori/bro/blob/main/docs/campaign/run-json.md). A run is a folder with `run.json` (who, when, which commit, scenario, seed, floor, the checks with id, part, status and detail, the timeline of the events, the series over time) and `trace.json` (at a fixed rate: the pose of the body, the position of every joint and foot, which feet carry weight, the centre of mass and the support polygon). `emu/check-run-json.py` validates a folder. `emu/site/make-fixture.py` writes synthetic runs (a walk, a walk with a failed check, an almost empty run) for the tests of the site.
  - Done-check: `python emu/site/make-fixture.py /tmp/r1 --variant walk && python emu/check-run-json.py /tmp/r1` exits 0; `pytest emu/tests/test_contract.py` passes: the validator accepts every variant of the fixture and refuses each of the broken runs of the test with a message that names the field.
  - Out of scope: the emulator itself.
- [x] 2.10 (f938228, merged; 2026-12-20: `pytest emu/tests/test_servo.py` passes, 25 tests, and `make check` is green on a clean clone, run by the builder and again by the session; the maker's library is a copy under `third_party/FTServo_Python` because it cannot be installed with pip: the session compared it with the maker's repository at commit 9e6e342, no difference, and a test of the hashes fails when a file is edited; the read of 12 servos takes 5.480 ms on the virtual clock, the write and the read 6.520 ms against the 6.38 of the design, whose write packet was 12 bytes short: the design is corrected; the address of the status register, the units of acceleration and current and the behaviour above the stall torque are estimates, marked so; nothing was compared with a real servo) Fake servos on a fake bus. Depends: 2.2.
  - What: a model of the servo at the level of its memory table and of its packets (ping, read, write, the write and the read of many servos at once, a bad checksum, no answer), on a half-duplex line where each byte takes its time at 1 Mbit/s on a virtual clock. The motion follows the limits of speed and acceleration of the parameter file; load, current, voltage and temperature are computed. A scenario can inject faults: a servo that goes silent, a leg without power, a noisy line, a low voltage. What the sources do not give (the delay of the answer, the thermal constants) is a parameter marked as an estimate.
  - Done-check: `pytest emu/tests/test_servo.py` passes: the maker's Python library (MIT), unchanged, pings, reads and writes 24 fake servos, one by one and many at once, and gets what it wrote; a read of 12 servos at once takes on the virtual clock the time of the [design](design.md#time-on-the-bus) within 10 %; each fault gives the expected error.
  - Out of scope: the floor; the C driver.
- [x] 2.11 (42c170a, ec4ac3f, merged; 2026-12-20: `make -C bus test` prints `bus_answers`, `bus_fuzz` (300,000 streams), `bus_packets` and `bus_smoke: PASS` under the sanitizers, `pytest emu/tests/test_bus_driver.py` passes with 18 tests and `make check` is green on a clean clone, run by the builder and again by the session; the bytes of the driver equal those of the maker's library for the five kinds of packet; one full cycle of two buses takes 6.520 ms on the virtual clock, 7.020 ms with one silent servo on each bus, of the 20 ms of the loop; with the checksum broken the 18 tests fail, and without the bound of the receive buffer the sanitizer stops the fuzz (seen by the builder); a cut answer in the middle of a read of many is reported as a bad checksum and not as a short answer: only the last one can be told apart; the quiet time after a damaged answer, 1.2 ms, is an estimate that comes from the fake servo; not built for the chip, no real servo) The driver of the servo bus, on the PC. Depends: 2.10.
  - What: the driver of [design D11](design.md#d11-the-driver-of-the-servo-bus-is-ours) as a library in portable C (`bus/`), with the serial port behind a few functions and no dynamic memory: ping, read, write, and the two commands that address all the servos of a bus at once. It never waits: it is given the time and the bytes that have arrived, and it says what to send, so that two buses overlap in time without threads ([emulation page](../emulation.md#the-line-between-real-and-fake)). Built for the PC it is loaded by the emulator, and its serial port is the fake bus.
  - Done-check: `pytest emu/tests/test_bus_driver.py` passes: against the fake bus the driver writes the goals of 12 servos with one packet and reads them back with one request; a silent servo, a bad checksum and a short answer each give their own error code within the timeout, and the next cycle is clean; the test prints the time of one full cycle of two buses on the virtual clock, and it is below 10 ms of the 20 ms of the control loop. The C tests run under the address and undefined-behaviour sanitizers without findings.
  - Out of scope: the real serial ports (task 5.2).
- [x] 2.12 (8d769a1, de0eaba, 0d720ea to b37ef23, merged; 2026-12-21; done in three parts, each with its evidence here) The emulated body on the first floor. Depends: 2.4, 2.9, 2.11. Part 1, the first floor (`emu/floor.py`): done, 8d769a1, merged on 2026-12-20; `pytest emu/tests/test_floor.py` passes with 13 tests and `make check` is green on a clean clone, run by the builder and again by the session; standing, the eight feet carry the weight with a margin of 168 mm, and 113 mm with four legs lifted; the torque on a femur is 2.82 kg·cm against the 3.89 of the design, which leaves out the weight of the leg itself: the foot force alone gives 3.89; one step takes 0.8 ms; the body is rigid, so a short leg lifts its foot and does not make the body lean; the stiffness of the belly, the height of the centre of mass of the body and the slip threshold are estimates. Part 2, `body/` and the loop of the world (`emu/world.py`): done, de0eaba, merged on 2026-12-20 together with the gaits; `make -C body test` prints `body_smoke`, `body_legs` and `body_link: PASS`, `pytest emu/tests/test_body.py` passes with 15 tests and `make check` is green on a clean clone, run by the builder and again by the session; the loop ticks every 20,000 us for a minute of virtual time with no overrun, a cycle of the buses takes 6.6 ms, a silent servo is a bus fault in the timeline after 60 ms, a twist is dropped after 0.500 s and the link after 5.006 s; with the twist watchdog made three times longer the test fails; a minute of emulated time takes 3.4 s, thanks to a wire that moves whole packets and to servos that sleep when idle: both are compared with the plain ones by a test; no floor was attached yet. Part 3, `emu/run.py`, the scenarios and the run folder: done, merged on 2026-12-21; on a clean clone `python emu/run.py --scenario stand_sit --check` and `--scenario servo_silent --check` exit 0 without a display with 10 and 7 checks passed, `emu/check-run-json.py` accepts their folders, the same seed gives the same bytes of `trace.json` and a `run.json` equal outside the volatile fields, and `make check` is green with the real runs in the site (136 checks of the replay), run by the builder and again by the session; in `stand_sit` the body starts and ends on its belly with the torque and the power off, stands at 60.0 mm, no joint nearer than 2.1 degrees to a limit, the largest scrub 0.41 mm, the smallest margin 113 mm; in `servo_silent` the fault is in the timeline 60 ms after the servo went silent, the body sits down and ends in `fault`, a `sit` is refused until the servo is back; with the silent servos ignored in `body/src/legs.c` the scenario exits 1, with zero torques from the floor a check fails (seen by the builder); the session looked at the replay of both runs; the same-bytes rule of the done-check holds for `trace.json`, and for `run.json` when the start time is given, because the start time is in it; the resistance of the battery (0.15 ohm) is an estimate; finding F5 below came from looking at the replay.
  - What: `body/`, the program of the robot without the machine under it (the control loop, the handling of the protocol messages, the watchdogs, in portable C). `emu/run.py` runs a scenario: body, core and driver, built for the PC as one library, drive 24 fake servos on two fake buses, and the quasi-static floor of the [design](design.md#the-emulator) gives the pose of the body, the feet that carry weight, the torque of each joint, the centre of mass and its margin. It writes the run folder of task 2.9. First scenarios: `stand_sit`, and `servo_silent` (one servo stops answering while the body stands).
  - Done-check: `python emu/run.py --scenario stand_sit --check` exits 0 without a display, and `emu/check-run-json.py` accepts its folder; the same seed gives the same bytes in `run.json` and `trace.json`; in `stand_sit` the body starts and ends on its belly with the torque off and no joint leaves its limits; in `servo_silent` the fault is in the timeline within 100 ms and the body does what the [safety rules](design.md#safety) and the state table say.
  - Out of scope: walking (it comes with task 2.5); the second floor (task 2.6).
- [x] 2.13 (44b9473, fa4cd90, 2d6d237, merged; 2026-12-20: on a clean clone `add-run.py` then `check-site.py` exit 0, `test-replay.py` ends with `115 checks, 0 failed` in a headless Chrome and `make check` is green with the replay test run and not skipped, by the builder and again by the session; the views are four: above, side, front, oblique; a view shifted by 3 pixels makes the test fail and name the view, an address of the outside in a template makes `check-site.py` fail (seen by the builder); the session looked at the page of a walk at 1400 px in the light and in the dark theme and at 390 px: readable; the history and the fake-body pages were not looked at; only Chrome; only the fixture, no run of the emulator yet; findings F1 to F3 below) The report site and the replay in three views. Depends: 2.9.
  - What: a generator in Python, standard library only, on the pattern of bro's `emu/site/` (same owner, MIT license): static pages, no request to the outside, charts as SVG. Pages: the last run, one page for each run, the history, the fake body (what is emulated and what is not). The replay of the [design](design.md#the-emulator): one clock; the views from above, from the side and from the front, and the oblique one; the state, the command, the load and the temperature of each servo, the bus, the power; the list of the events; the controls of bro's replay. No start by itself; readable without JavaScript.
  - Done-check: `python emu/site/add-run.py --site /tmp/site --run /tmp/r1 && python emu/site/check-site.py /tmp/site` exits 0; two builds give the same bytes; `python emu/site/test-replay.py /tmp/site` exits 0 with a headless Chrome: in each of the three views, at three instants, the drawn position of every foot equals the one computed from `trace.json` within one pixel; the speeds 2x to 16x are within 10 % of the measured 1x; the keyboard works; the console has no error and no failed request; the page is readable with JavaScript off.
  - Out of scope: publishing the site; real runs (the fixture of task 2.9 is enough).
- [ ] 2.14 The runs of CI can be replayed. Depends: 2.12, 2.13, 1.9. **Unblocked on 2026-12-21** by decision 1.15: first the repository `brody` is created on GitHub and `plan` is pushed as `main`, then this task, with the site of the runs published on GitHub Pages as bro does. The repository is public since 2026-12-21, https://github.com/gdassori/brody, and the first run of `check.yml` on GitHub was green (152 checks of the replay in Chrome, 168 tests, `brody: all checks passed`, 5 minutes). **In progress** since 2026-12-21 on the branch `task/2.14-ci-replay`. The branch `gh-pages` exists with an empty history (fb8ec42, only `.nojekyll`) and GitHub Pages serves it at https://gdassori.github.io/brody/ (source `gh-pages`, root): the site is empty until the first publication from `main`.
  - What: the workflow `emu.yml` runs the scenarios on every pull request and on the main branch, validates the run, writes the table of the checks in the summary of the job, and keeps the run folder and the built site as artifacts for 90 days. `make replay RUN=<number of the CI run>` downloads the artifact and opens it in the local site; `make replay-local` does the same with the last local run, without network. On the main branch the site with the history is published where the kind of repository allows it (to be checked for a private repository).
  - Done-check: a pull request shows the job green with the table of the checks; on a clean clone `make replay RUN=<that run>` builds the site with that run and `emu/site/check-site.py` exits 0; `make replay-local` exits 0 with the network off.
  - Out of scope: bro's own report site.
- [ ] 2.15 The real firmware in the emulator. Depends: 5.1, 2.12.
  - What: first a check of the sources: can Espressif's version of QEMU run an image for the ESP32-S3 with its serial ports connected to a program on the PC? If it can, the firmware image boots in QEMU with its servo buses connected to the fake buses, one QEMU for each controller of the parameter file. If it cannot, `emu/README.md` says what is missing, with the sources, and the build of the core and the driver for the PC stays the only emulated controller.
  - Done-check: either `python emu/run.py --scenario stand_sit --controller qemu --check` exits 0 in CI, or the page has the section with the sources and the reason and the task is closed as withdrawn.
  - Out of scope: emulating the Wi-Fi.
- [ ] 2.16 The emulator, live. Depends: 2.8, 2.13.
  - What: `make emu` runs the emulator in real time, serves the body protocol on a local port and a page with the same three views, live. `brodyctl --emu` drives it. A live session can be saved as a run and added to the site.
  - Done-check: `python emu/tests/test_live.py` exits 0 with a headless Chrome: after `brodyctl --emu stand` the height of the body drawn in the side view reaches the standing height of the parameter file within 5 %; after `sit` it is back on the belly; the saved session passes `emu/check-run-json.py`.
  - Out of scope: a 3D view.
- [x] 2.17 (a05672e; 2026-12-20: `python3 docs/drawing/build.py --check` exits 0; the page has no address of the outside; the purchases sum to 160.34, 779.94 and 171.00 EUR, 1,111.28 in all, and the mass to 3,460 g, as in the hardware page; looked at in the light and in the dark theme at 1400 px by the session; the width of a phone was looked at by the builder only, before the last change of layout; not opened in other browsers) The drawing page. No dependency: it is part of the design.
  - What: asked by the user on 2026-12-20 ("voglio un bell'SVG in page con dimensioni, highlight giunture, componenti, SBOM, etc."). `docs/drawing/index.html`, generated by `docs/drawing/build.py` from `params/robot.toml`, the tables of the [hardware page](../hardware.md) and `docs/drawing/software.toml`: the robot in three aligned views with its dimensions, the 24 joints with their numbers and their travel, one leg larger, the components with their place, power and data as a diagram, the bill of materials, the mass budget and the list of the software with its licenses. The sketch of the replay views of the [emulation page](../emulation.md#the-views) is generated by the same code.
  - Done-check: `python3 docs/drawing/build.py --check` exits 0; the page makes no request to the outside; it is readable in the light and in the dark theme and at the width of a phone; the sums of the three purchases shown in the page equal those of the hardware page.
  - Out of scope: the CAD (phase 3); deciding the final geometry (gate A, task 3.2).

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

- [ ] 4.1 The bench tool for the servos. Depends: 2.10; the hardware waits for the delivery.
  - What: `tools/servo.py` with `scan`, `set-id`, `center`, `read` and `limits`, over the USB adapter, built on the maker's Python library (MIT); a page with the procedure to give each servo its number before it is mounted. It is written and tested against the fake servos of the emulator before the servos arrive.
  - Done-check: before the delivery, `pytest tools/tests` passes against the fake servos; after it, `tools/servo.py scan` lists three servos with numbers 11, 12 and 13 (leg 1: ten times the leg plus the joint) and prints voltage and temperature for each.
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
- [ ] 5.2 The servo buses on the controller. Depends: 5.1, 2.11, 4.1, delivery of the controller.
  - What: the driver of task 2.11, already tested against the fake servos, on the two real half-duplex buses; it is written for this project ([design D11](design.md#d11-the-driver-of-the-servo-bus-is-ours)), with one write and one read of all servos in each cycle of the control loop.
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

## Open findings

Found on the way and not fixed in the task that found them. Each is closed in the diary with its evidence.

- F1 (minor, site, task 2.13): in the oblique view a leg label near the lower edge is cut, and in the front view the names of the four legs of a side are drawn on top of each other. Fix: keep the labels inside the frame and stagger them.
- F6 (minor, site): the command in force is shown as the raw text of the message ("twist vx_m_s 0.072"); it should read as a sentence with units. Fix with F1 and F2.
- F2 (minor, site, task 2.13): the caption of the view from above says "forward is up", but the view keeps the axes of the room: after a turn the caption is wrong. Fix: say what is up, or turn the caption with the mode.
- F4 (major for gate A, gait, task 2.5): with the step of 50 mm and half of the servo speed, the tetrapod meets goal G2 with 5 % to spare (2 m in 28.5 s of the 30 allowed) and the wave does not meet G2 or G3 at all (86 s and 64 s). Fix: gate A (task 2.7) tunes the step length and the share of the servo speed; a step of about 65 mm would give 90 mm/s, if the reach allows it, which was not tried. Until then the wave is the slow and safe gait, not the one of the goals.
- F5 (major, safety, core, found in the replay of `servo_silent`): when a femur servo is stuck and the body sits down because of the fault, the sequence still lifts the feet in two groups to move them to the rest reach while the stuck leg holds the body up: at 9.2 s the body is tilted on three feet with a stability margin of 3 mm (0.08 mm at the worst instant), and the floor raises about 80 slip events. It does not tip in the emulator, by a hair. Fix: after a servo or a bus fault the body lowers itself where its feet are and switches the torque off, without the steps that move the feet; a check of the scenario holds the margin. **First attempt, 2026-12-21** (branch `fix/f5-fault-sit`, commit 9549586, not merged): the body now lowers where its feet are and the torque is off 0.75 s after the fault instead of 5 s, with 19 slip events instead of 49; but the new check `safe-sit` still fails: the smallest margin is 2.1 mm and the body is on three points, because a femur stuck at its standing angle keeps its foot down while the others give way, and the body turns about that foot. Lowering alone cannot fix it. **Second attempt, to do**: the fault event carries the number of the servo that does not answer, and the leg of that servo takes its foot off the floor with the joints that still answer before the body goes down on the seven others. A leg whose three servos are all stuck cannot get out of the way: for that case the rule and its check are to be written with what the emulator shows.

## Diary

Closed findings and changes of plan, with the date and the evidence.

- 2026-12-21, F3 closed (a check had no time, so the page guessed the instant of the first failed check): a check may now carry an optional time `t` ([run format](run-json.md)), the validator accepts it, the scenarios write it and the site uses it, with the old guess as the fallback; a test of `emu/tests/test_run.py` covers it; commit 44718e8.
- 2026-12-21, the run format names the state 5, `fault`, which the emulator writes; the contract listed 0 to 4.
