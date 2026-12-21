[brody](../../README.md) › [The plan](tasks.md) › `run.json` contract

# The format of a run (schema 1)

It is the contract between the emulator ([task 2.12](tasks.md)), which writes a run, and the report site ([task 2.13](tasks.md)), which replays it. The log of the real robot will be written in the same format in phase 5, so that a real walk is replayed by the same site. It follows the pattern of [bro's contract](https://github.com/gdassori/bro/blob/main/docs/campaign/run-json.md) and keeps its names wherever the same thing is meant; [what differs](#where-it-differs-from-bros) is at the end. The reasons are in the [emulator design](../emulation.md#a-run).

The writer may add fields; it may not rename the ones listed here or change their meaning. A run made before a field was added stays valid and is replayed as it was: the additions of [the senses](#the-senses) are all optional together. The reader ignores the fields it does not know. The validator is [`emu/check-run-json.py`](../../emu/check-run-json.py); a synthetic run for the tests of the site is written by [`emu/site/make-fixture.py`](../../emu/site/make-fixture.py).

## The folder of a run

| File | Holds | Size |
|---|---|---|
| `run.json` | who ran what and what came out of it: the run, the robot, the checks, the timeline, the series | under 200 KB for a minute, under 350 KB with the [senses](#the-senses) |
| `trace.json` | where the body and every joint were, 20 times a second | about 0.5 MB for a minute of walking; the limit is 1 MB |
| `console.log` | what the body printed, as UTF-8 text; it may be empty but the file is there | |

The folder is named after the id of the run. All three files are written by the emulator and are never edited. A run folder is what CI keeps and what the site reads: nothing in it points outside it.

**Volatile fields.** Three fields are not the same at every run of the same commit and seed: `run.id` (it holds the start time), `run.started_utc` and `run.url` (the link to CI). They live only under `run`. Everything else (the rest of `run`, `robot`, `checks`, `timeline`, `series`, the whole of `trace.json`, `console.log`) must be identical for the same commit and seed, byte for byte once parsed. `check-run-json.py --same RUN_A RUN_B` compares two runs outside the volatile fields: task 2.12 uses it to prove that the same seed gives the same run.

## `run.json`

A small complete example (it goes with the example of the trace below; a real run has far more checks, events and series):

<!-- example: run.json -->
```json
{
  "schema": 1,
  "run": {
    "id": "local-20261220T080000Z",
    "started_utc": "2026-12-20T08:00:00Z",
    "duration_s": 0.05,
    "commit": "0000000000000000000000000000000000000000",
    "branch": "main",
    "url": null,
    "scenario": "stand_sit",
    "seed": 1,
    "floor": "quasi-static",
    "controllers": [{"name": "legs", "kind": "native"}]
  },
  "robot": {
    "legs": [
      {"name": "L1", "number": 1, "bus": "A", "mount": [675, 750], "angle": 5000},
      {"name": "R1", "number": 2, "bus": "B", "mount": [675, -750], "angle": 5000},
      {"name": "L2", "number": 3, "bus": "B", "mount": [225, 750], "angle": 1500},
      {"name": "R2", "number": 4, "bus": "A", "mount": [225, -750], "angle": 1500},
      {"name": "L3", "number": 5, "bus": "A", "mount": [-225, 750], "angle": -1500},
      {"name": "R3", "number": 6, "bus": "B", "mount": [-225, -750], "angle": -1500},
      {"name": "L4", "number": 7, "bus": "B", "mount": [-675, 750], "angle": -5000},
      {"name": "R4", "number": 8, "bus": "A", "mount": [-675, -750], "angle": -5000}
    ],
    "lengths": {"coxa": 450, "femur": 750, "tibia": 1150, "body_length": 1800, "body_width": 1500},
    "masses": {"servo": 70, "head": 300, "total": 3480},
    "params_sha256": "cc8c518510a2ce35169fef39c909f64900b9f20dd18c0137ce3fc9b22bbf6f55"
  },
  "checks": [
    {"id": "belly-on-floor", "part": "body", "status": "pass", "detail": "the belly rests on the floor at 0.00 s"},
    {"id": "stand-up", "part": "body", "status": "skip", "detail": "skipped: the run is 0.05 s long"}
  ],
  "timeline": [
    {"t": 0.0, "actor": "host", "part": "body", "what": "command: stand"}
  ],
  "series": {
    "state": {"unit": "state", "part": "body", "points": [[0.0, 0], [0.05, 0]]}
  }
}
```

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `schema` | integer | | Always `1`. |
| `run.id` | string | | A unique name usable as a folder name (`[A-Za-z0-9._-]`). Locally `local-AAAAMMGGTHHMMSSZ`; in CI the number of the CI run. **Volatile.** |
| `run.started_utc` | string | | Start, UTC, ISO 8601 with `Z`. **Volatile.** |
| `run.duration_s` | number | s | Duration of the run on the virtual clock. The trace lasts as long, within one frame. |
| `run.commit`, `run.branch` | string or null | | Commit and branch of the repository (`null` if there is none). For a run born from a pull request: the head commit and the branch of the pull request, not the temporary merge. |
| `run.url` | string or null | | Page of the run in CI; `null` locally. **Volatile.** |
| `run.scenario` | string | | Name of the scenario: `stand_sit`, `servo_silent`, `walk_2m`, and so on ([scenarios](../emulation.md#scenarios)). |
| `run.seed` | integer | | The seed of the scenario. The same commit and seed give the same run. |
| `run.floor` | string | | `quasi-static` (the first floor) or `mujoco` (the second). |
| `run.controllers` | list | | One `{name, kind}` for each emulated controller: `name` says what it runs (`legs`, `link`), `kind` says how (`native` for the C code built for the PC, later `qemu`). |
| `robot.legs` | list of 8 | | One for each leg, in the order of `trace.json`: `name` (`L1` to `R4`), `number` (1 to 8), `bus` (`A` or `B`), `mount` (`[x, y]` of the coxa axis in the body frame, tenths of a millimetre), `angle` (direction of the leg in the horizontal plane, hundredths of a degree). Same as [`params/robot.toml`](../../params/robot.toml), in the integer units of the trace. |
| `robot.lengths` | object | 0.1 mm | `coxa`, `femur`, `tibia` (the three segments of a leg), and `body_length`, `body_width` (optional). |
| `robot.masses` | object | g | `servo`, `head`, `total` (the whole robot, as the emulator takes it). |
| `robot.params_sha256` | string | | SHA-256 of the bytes of the parameter file the run used, 64 lower-case hex digits. |
| `checks` | list | | One for each check, in the order the scenario lists them. |
| `checks[].id` | string | | Unique within the run; the name of the check. |
| `checks[].part` | string | | The piece it belongs to (see [the `part` field](#the-part-field)). |
| `checks[].status` | string | | `pass`, `fail` or `skip`. |
| `checks[].detail` | string | | One line (no newline); for a `skip` it says why. |
| `checks[].title` | string | | Optional: a short name for people. |
| `checks[].t` | number | s | Optional: the instant the check is about (for a failed check, the first instant where it failed), between 0 and `run.duration_s`. The site shows the replay at this instant for the first failed check; without it, it guesses from the timeline. |
| `timeline` | list | | What happened, in order of time. |
| `timeline[].t` | number | s | From the start of the run, between 0 and `run.duration_s`. Never goes back. |
| `timeline[].actor` | string | | `env` (the fake world acts: a person, the floor, an injected fault), `host` (the server or the scenario gives a command), `body` (the robot does something). |
| `timeline[].part` | string | | The piece it belongs to. |
| `timeline[].what` | string | | One line of text. |
| `senses` | object | | Optional: present if the run records the [senses](#the-senses). `feet_range_kpa`, `touch_on_kpa`, `touch_off_kpa`: the end of the scale of the pressure sensors and the two thresholds of the touch, in kPa. |
| `series` | object | | One entry for each series, by name. May be empty. |
| `series.NAME.unit` | string | | Unit of the values (`mm`, `V`, `%`, `state`, ...). |
| `series.NAME.part` | string | | The piece it belongs to. |
| `series.NAME.title` | string | | Optional: a name for people. |
| `series.NAME.points` | list | | `[t, value]` pairs: `t` in seconds, between 0 and `run.duration_s`, never going back; `value` a number, or `null` where there is none. |

### The series

Names the emulator writes (a writer may add others; the site draws what it finds):

| Name | Unit | Meaning |
|---|---|---|
| `state` | state | The state of the body: 0 rest, 1 standing up, 2 standing, 3 walking, 4 sitting down, 5 fault. |
| `stability_margin` | mm | Distance from the centre of mass, seen from above, to the nearest edge of the support polygon; negative outside. |
| `servo_NN_load` | % | Load of servo NN (its number is 10 times the leg number plus 1 coxa, 2 femur, 3 tibia). |
| `servo_NN_current` | mA | Current of servo NN. |
| `servo_NN_temperature` | C | Temperature of servo NN. |
| `bus_a_exchange_ms`, `bus_b_exchange_ms` | ms | Time of one exchange on the bus. |
| `bus_a_failed`, `bus_b_failed` | count | Failed packets since the start. |
| `voltage`, `power` | V, W | At the battery. |

A run that records the senses has more: see [the senses](#the-senses). The design also lists the command in force, the pose, the scrub and the force on each foot: they are series with their own names, and a series may be missing.

### The `part` field

It says which piece a check, an event or a series belongs to; the site makes one panel of each. A value not in the table is not an error: the site shows it in a panel with that name.

| `part` | Piece |
|---|---|
| `body` | the body as a whole: standing up, sitting down, state |
| `gait` | walking, turning |
| `stability` | the centre of mass and the support polygon |
| `feet` | contact of the feet with the floor |
| `legs` | the joints of the legs |
| `servo` | one servo: load, current, temperature |
| `bus` | the two servo buses |
| `power` | battery, voltage, current |
| `people` | people in the room |
| `safety` | watchdogs, stops, faults |
| `link` | the link to the server |
| `system` | anything else of the run itself |

## `trace.json`

A header, then one array of integers for each frame. Frames come at a fixed rate of 20 a second: frame `i` is at `i * 50` ms, from 0, and the trace lasts `(frame_count - 1) / 20` seconds. The site only projects points onto planes: it has no kinematics of its own, so the trace holds **positions**, not joint angles.

**Frame.** x forward, y left, z up, origin on the floor; the room, not the body. Lengths are whole tenths of a millimetre (integer); angles whole hundredths of a degree (integer); time is whole milliseconds. Right-handed rotations: yaw about z (counter-clockwise from above is positive), pitch about y (positive lowers the nose), roll about x (positive raises the left side). The order of the three rotations is yaw, then pitch, then roll. A writer keeps yaw continuous (it is not wrapped at 180 degrees), so that the change between two frames stays small.

**Compact.** The layout of a frame is declared once in the header, in `layout`. A frame is the numbers of the fields one after the other. A field with `"delta": true` holds, in every frame after the first, the **change since the previous frame**, number by number; the first frame holds the absolute values. A foot that stays on the floor then costs a row of zeros. To read a trace: for each frame `k > 0` and each number `j` of a delta field, `value[k][j] = value[k-1][j] + frame[k][j]`. The fields without `delta` are always absolute.

| Field | Size | Delta | Content |
|---|---|---|---|
| `t_ms` | 1 | no | The time of the frame in ms; it is `i * 50`. |
| `pose` | 6 | yes | `x, y, z` of the origin of the body, then `yaw, pitch, roll`. The origin is the centre of the body in plan, on the underside of the lower plate: `z` is the height of the belly above the floor (0 at rest, 600 for 60 mm standing). |
| `corners` | 12 | yes | The four corners of the belly, each `x, y, z`: front left, front right, rear right, rear left. |
| `head` | 3 | yes | `x, y, z` of the centre of the head (the camera). |
| `legs` | 96 | yes | For each leg in the order of `trace.legs`, for each point in the order of `trace.leg_points`, `x, y, z`: 8 x 4 x 3. |
| `touch` | 8 | no | One flag for each leg: 1 if its foot touches the floor, 0 if not. |
| `com` | 3 | yes | `x, y, z` of the centre of mass of the whole robot. |
| `support` | 1 + 2 * `max_support` | no | The polygon of the points that touch the floor, seen from above: first the number `n` of vertices, then `n` pairs `x, y` in counter-clockwise order, then zeros up to the end of the field. For a polygon with fewer than 3 vertices the margin is not defined. |
| `people_present` | `max_people` | no | One flag for each person slot: 1 if the person is in the room. Present only if `max_people` is more than 0. |
| `people` | 3 * `max_people` | yes | For each slot `x, y, yaw`: the centre of the person on the floor and where they face. Zeros while absent. |

The four points of a leg, for one leg of the table above:

| Point | What |
|---|---|
| `coxa` | a point of the axis of the coxa joint (vertical when the body is level), at the height of the femur axis |
| `femur` | a point of the axis of the femur joint, in the vertical plane of the leg |
| `tibia` | a point of the axis of the tibia joint, in the same plane |
| `foot` | the point of the foot that touches the floor |

Consecutive points are as far apart as the lengths of the leg: `coxa` to `femur` is `robot.lengths.coxa`, `femur` to `tibia` is `femur`, `tibia` to `foot` is `tibia`.

| Header field | Meaning |
|---|---|
| `schema` | Always `1`. |
| `rate_hz` | Always `20`. |
| `frame_count` | The number of frames. May be 0 or small for a run that stops at once. |
| `units` | `{"time": "ms", "length": "0.1 mm", "angle": "0.01 deg"}`: a reminder, always these. |
| `legs` | The 8 leg names, the same as `robot.legs[].name` and in the same order. |
| `leg_points` | `["coxa", "femur", "tibia", "foot"]`. |
| `max_support` | The most vertices a support polygon may have (at least 3; 8 is enough for 8 feet). |
| `max_people` | The number of person slots (0 if the scenario has no people). |
| `layout` | The fields of a frame in order: `{name, size, delta}`. The ones in the table must all be there (`people_present` and `people` together, or neither). A writer may add fields of its own after them. |
| `frames` | The frames. |

A complete example of two frames of a body lying on its belly (the first is absolute; in the second nothing has moved, so the deltas are zero):

<!-- example: trace.json -->
```json
{"schema":1,"rate_hz":20,"frame_count":2,
 "units":{"time":"ms","length":"0.1 mm","angle":"0.01 deg"},
 "legs":["L1","R1","L2","R2","L3","R3","L4","R4"],
 "leg_points":["coxa","femur","tibia","foot"],
 "max_support":8,"max_people":1,
 "layout":[
  {"name":"t_ms","size":1,"delta":false},
  {"name":"pose","size":6,"delta":true},
  {"name":"corners","size":12,"delta":true},
  {"name":"head","size":3,"delta":true},
  {"name":"legs","size":96,"delta":true},
  {"name":"touch","size":8,"delta":false},
  {"name":"com","size":3,"delta":true},
  {"name":"support","size":17,"delta":false},
  {"name":"people_present","size":1,"delta":false},
  {"name":"people","size":3,"delta":true}],
 "frames":[
  [0,0,0,0,0,0,0,900,750,0,900,-750,0,-900,-750,0,-900,750,0,300,0,1055,675,750,200,1020,1039,200,1181,1174,920,1709,1618,0,675,-750,200,1020,-1039,200,1181,-1174,920,1709,-1618,0,225,750,200,341,1185,200,396,1388,920,574,2054,0,225,-750,200,341,-1185,200,396,-1388,920,574,-2054,0,-225,750,200,-341,1185,200,-396,1388,920,-574,2054,0,-225,-750,200,-341,-1185,200,-396,-1388,920,-574,-2054,0,-675,750,200,-1020,1039,200,-1181,1174,920,-1709,1618,0,-675,-750,200,-1020,-1039,200,-1181,-1174,920,-1709,-1618,0,1,1,1,1,1,1,1,1,60,0,350,8,-1709,-1618,-574,-2054,574,-2054,1709,-1618,1709,1618,574,2054,-574,2054,-1709,1618,0,0,0,0],
  [50,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,1,1,1,1,1,0,0,0,8,-1709,-1618,-574,-2054,574,-2054,1709,-1618,1709,1618,574,2054,-574,2054,-1709,1618,0,0,0,0]
 ]
}
```

## The senses

Task 2.18 gave the body eight pressure sensors (one under each foot) and an inertial sensor ([D13](design.md#d13-the-senses-are-in-the-software-before-they-are-in-the-hardware)). A run that records them has the block `senses` in `run.json` and, all together, the series and the trace fields below; a run with none of it is valid and the site draws it as before. The values are the ones the body computes from the readings of the fake sensors (the pressures over their zero, the touch, the centre of pressure, the attitude), next to what the floor says.

| Where | Name | Unit | Meaning |
|---|---|---|---|
| series | `pressure_NAME` (one for each leg, `pressure_L1` to `pressure_R4`) | kPa | The pressure of the foot over its zero, as the body has it. Part `feet`. |
| series | `cop_x`, `cop_y` | mm | The centre of pressure as sensed, in the body frame (x forward, y left); `null` where it is not valid. Part `stability`. |
| series | `cop_valid` | flag | 1 where the centre of pressure as sensed is valid (the pressures are enough), else 0. |
| series | `cop_floor_x`, `cop_floor_y` | mm | The centre of pressure of the floor itself, in the body frame: the places of the feet that bear weight, weighted by their forces; `null` where nothing bears weight. |
| series | `roll_sensed`, `pitch_sensed` | deg | Roll and pitch as the inertial sensor gives them (the true ones are in `pose` of the trace). Part `body`. |
| trace field | `touch_sensed` (8, not delta) | flag | The touch of each foot as the body senses it (the pressure, or the load of the servos where the sensor is not trusted): 0 or 1. |
| trace field | `trusted` (8, not delta) | flag | 1 if the sensor of the foot is trusted, 0 if the body doubts it: 0 or 1. |
| trace field | `cop_sensed` (3, not delta) | | `valid` (0 or 1), then `x, y` of the centre of pressure as sensed, in the room, in tenths of a millimetre (zeros where it is not valid). |
| trace field | `pressure_sensed` (8, not delta) | 0.01 kPa | The pressure of each foot over its zero, as the body has it (the site colours the feet with it). Negative values are noise below the zero. |
| trace field | `at_end_of_scale` (8, not delta) | flag | 1 if the reading of the sensor of the foot is at the end of its scale (the pressure is then at least `feet_range_kpa` less the zero and means "at least this much"). |
| timeline | `sensor of foot NAME is not trusted`, `sensor of foot NAME is trusted again` | | Events of the body, part `feet`, at the instant the body stops trusting a sensor and the instant it trusts it again. The text is exact: the validator reads it. All the sensors are trusted at the start. |

The five trace fields come after the others in `layout`, together or not at all. The series are sampled like the others (10 a second); the trace fields are in every frame.

## `console.log`

Plain UTF-8 text: what the body printed, one line each, in order. It may be empty, and the file must exist. The site shows it as it is.

<!-- example: console.log -->
```text
[  0.000] host command: stand
[  0.000] body state: rest
```

## The ground

Task 2.20 gave the first floor a ground that is not one plane ([D14](design.md#d14-the-ground-reflexes-first-a-learned-gait-only-if-it-beats-them)). A run on flat ground has **no** member `ground` and none of what follows, and is as it always was; a run made before this task stays valid. A run on a ground of pieces has the member `ground`, one more series and some events of the floor in the timeline. The reader that does not know them ignores them.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `ground.pieces` | list | | At least one piece, in the order the scenario gave them. The height of the ground at a point is the sum of what the pieces add. The room frame is the one of the trace (x forward at the start, y to the left, z up, the flat ground at z = 0); every piece is a band across the path, as wide as the room along y. |
| `ground.pieces[].kind` | string | | `sill`, `step`, `ramp` or `carpet`. |
| `sill` | | m | `x` (where it starts), `width` and `height`, all positive besides `x`: a bar with a vertical face at each side. |
| `step` | | m | `x` and `height` (not zero; negative is a step down): the ground beyond `x` is `height` higher, with a vertical face at `x`. |
| `ramp` | | m, degrees | `x` and `angle` (above 0 and below 45), and optionally `length`: from `x` the ground climbs at `angle` and, after `length`, stays at that height (without `length` it climbs for ever). It has no face. |
| `carpet` | | m, N/m, m | `x`, `width`, `stiffness` and `limit` (all positive besides `x`): in the band the ground gives under each point that carries a force: it sinks the force over the stiffness, never more than the limit. It adds no height. |

The series `body_tilt` (deg, part `stability`) is the angle between the up of the body and true vertical. The trace is unchanged: it holds the poses and the points in the room, so the ground is not in it; the site that draws the ground reads `ground.pieces`.

The events are in the timeline, with `actor` `env` (they are the truth of the emulator, not what the body senses), and their words are fixed (a name of a leg, `L1` to `R4`, comes after the colon):

| `what` begins with | `part` | Meaning |
|---|---|---|
| `a foot touches early: L2, on ground 15.0 mm high, ...` | `feet` | A foot that was in the air meets the ground while it is still more than 3 mm above the depth where the gait puts it down: the height of the ground under it is in the text. |
| `a foot hits a side face: L2 crosses it 9.4 mm below its top, ...` | `feet` | The path of a foot in the air crosses the vertical face of a sill or a step below its top. The first floor does not simulate impacts: the foot is not stopped, and the event says so. |
| `a foot finds nothing: L2 is at the depth of its stance and 8.2 mm above the ground` | `feet` | A foot that the gait has brought down to its stance depth has no ground within 2 mm under it. |
| `the body tilts beyond 5 degrees: 7.3` | `stability` | The tilt crosses 5 degrees (once each time it crosses). |
| `the centre of mass leaves the support: 4.2 mm outside` | `stability` | The margin turns negative. |
| `the body tips`, `a foot slips: L2` | `stability`, `feet` | As on flat ground. |

The validator checks `ground` (a list of at least one piece; the kind; each field present, of the type and in the range of the table; no other field), that an event of this table names a leg of the robot and that a run with no `ground` has none of these events.

## What the validator enforces

`python emu/check-run-json.py RUN_DIR` exits 0 on a valid run and 1 otherwise, with one line on standard error for each problem, which starts with the path of the field (`checks[2].status`, `series.power.points[5]`, `trace.frames[4].touch[3]`). A missing file is named too.

- `run.json`, `trace.json` and `console.log` exist; the two JSON files are valid JSON.
- `schema` is 1 (and so is `trace.schema`).
- Every field of the tables above is there with its type; `run.floor` is `quasi-static` or `mujoco`; `checks[].status` is `pass`, `fail` or `skip`; `timeline[].actor` is `env`, `host` or `body`.
- Check ids are unique; a `skip` has a reason; details and event texts are one line; `checks[].t`, if there, is a number between 0 and `run.duration_s`.
- `robot.legs` has 8 legs with distinct names; `trace.legs` has the same names in the same order.
- `timeline[].t` and the times of every series never go back, and lie between 0 and `run.duration_s`.
- `trace.rate_hz` is 20; `frame_count` is the number of frames; every frame is an array of integers with exactly the length the layout declares; frame `i` has `t_ms` equal to `i * 50`.
- Every touch flag and every `people_present` flag is 0 or 1; the number of vertices of the support polygon is between 0 and `max_support`.
- The duration of the trace, `(frame_count - 1) / 20` seconds, equals `run.duration_s` within one frame (50 ms).
- The senses, if the run records them: the block `senses` has its three positive numbers; the series of the table above are all there with their unit; the five trace fields are there together with their size, and only if `senses` is; their flags are 0 or 1; the events of trust name a leg of the robot and alternate for each foot (not trusted, then trusted again), and the last one of each foot agrees with the `trusted` flag of the last frame.

The validator does not check the physics (that the legs are as long as they say, that a foot on the floor stands still): they are checks of the scenario, and the tests of the fixture check them for the fixture.

`python emu/check-run-json.py --same RUN_A RUN_B` exits 0 if the two runs are identical outside the volatile fields. Otherwise it exits 1 and prints, for up to ten fields, the path and the two values (`run.seed: 3 against 4`, `trace.frames[9][20]: 5 against 6`).

## The fixture

`python emu/site/make-fixture.py OUT_DIR --variant walk|walk-failed|empty|walk-senses|walk-ground [--seconds N] [--seed S] [--started TIME]` writes a synthetic run, for the tests of the site. It is not the emulator: its geometry is its own (a leg is three segments in a vertical plane), it reads the lengths and the mounts from the parameter file, and it only has to look like a walk and be self-consistent.

| Variant | What it holds |
|---|---|
| `walk` | The body stands up, walks about 2 m on an alternating gait (four feet down, four in the air, with a moment of eight down at each change), sits down. All checks pass. A person crosses the room. |
| `walk-failed` | The same, with a foot (R3) that slips 14 mm on the floor: the check `no-slip` fails, and the timeline has the event. |
| `walk-senses` | The `walk`, with the senses: the hose of foot L2 leaks halfway; its sensed touch drops out for 0.4 s (the sensed touch and the floor's disagree), then its sensor is not trusted and its touch is the floor's again. |
| `walk-ground` | The `walk` on a ground of pieces (a carpet, a sill, a step, a ramp): the run has the member `ground`, a series of the tilt of the body and events of the ground. The events are told from the geometry of the fixture's gait, not simulated, and its feet do not sink in the carpet. |
| `empty` | Three frames, no series, no event, one skipped check. Still valid. |

The same arguments give the same bytes, except the volatile fields; `--started` fixes those too. A walk of one minute (`--seconds 60`) has a `trace.json` of about 0.5 MB.

## Where it differs from bro's

| bro | brody | Why |
|---|---|---|
| `run.source` (`ci` or `local`) | not there | `run.url` is `null` locally; one field says it. |
| `run.scenario` names a camera test | names a body scenario | |
| `run.seed`, `run.floor`, `run.controllers` | new | A body run needs the seed to be repeated, and says which floor and which controllers made it. |
| `versions`, `camera`, `boot`, `gpio`, `media` | not there | They are about a camera. |
| `robot`, `trace.json` | new | The body is drawn from positions in the room. |
| `timeline[].actor`: `env`, `host`, `guest` | `env`, `host`, `body` | The thing that acts is the body, not a guest. |
| `checks[].title` required, `evidence` | `title` optional, no `evidence` | A run has no media files. |
| `series.NAME` has `title`, `part`, `points` | adds `unit` (required) | The unit is shown on the axis. |
| runs under 5 MB, with media | `run.json` and `trace.json` only, `trace.json` under 1 MB for a minute | |
| the validator checks the media and the pins | checks the trace | |

See also: [The plan](tasks.md) · [Design](design.md) · [Emulation](../emulation.md)
