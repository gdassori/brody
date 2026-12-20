[brody](../../README.md) › [The plan](tasks.md) › The body protocol

# The body protocol (version 1)

It is the contract between the server that drives the body (the home server, or a person with `brodyctl`) and the body: the real controller, and the emulated body, which answers exactly as the real one will ([task 2.8](tasks.md)). The decision behind it is [D6](design.md#d6-the-server-talks-to-the-body-in-velocities): the body listens, the client connects, the texts are JSON, one message in each WebSocket text frame. The server says how fast to go and how to stand; it never says where each leg goes.

The text of every message is read and written by one piece of C, [`body/src/codec.c`](../../body/src/codec.c) ([`codec.h`](../../body/include/brody/codec.h)), which the firmware and the emulator share. The examples in this page are checked against it by [`emu/tests/test_protocol_doc.py`](../../emu/tests/test_protocol_doc.py): an example that does not match the code fails `make check`. Where this page and the code could differ, the code is right and the page is wrong.

## What is fixed

- **Transport.** WebSocket (RFC 6455), plain `ws://`, on port 8765 by default, path `/`. Text frames only; a binary frame is answered with the error `bad_json`. A text frame holds exactly one JSON object. The emulated body listens on `127.0.0.1` and on no other address.
- **Every message is an object with `"t"` (its name) and `"v"` (the version, the integer `1`).** The names below are lower case. Numbers are JSON numbers, in the units named here: metres, radians, seconds, kilopascals, microseconds, volts, degrees Celsius. Booleans are `true` and `false`. A value that does not exist is `null`.
- **Time.** `time_us` in the messages of the body is the clock of the body in microseconds from its start (in the emulator, the virtual clock). It is not a date. Both sides count timeouts in the time of the body.
- **Limits of a text.** At most 1024 bytes (a longer one is refused with `too_long`); a frame above 4096 bytes closes the connection (WebSocket code 1009). At most 8 levels of nesting in all, the message itself being the first (`too_deep`).
- **Unknown members are ignored.** A message of the server may carry members that this page does not list for its name; the body reads past them (within the 8 levels). A member listed for another message (for example `vx` in a `stand`) is also ignored, whatever it holds.
- **The server may repeat a message.** Nothing is "once only" except where said.

## Opening the session

1. The client connects. The body sends nothing yet.
2. The client sends `hello`. The first message on a connection must be a `hello`; any other is answered with the error `no_session` (a `stop` too: send the `hello` first, it costs one frame).
3. The body answers with a `hello` of its own, which says the role given, the name of the body and its clock. If the body has already reported its state, a `state` follows.
4. From then on, while a commander is there, the body sends `state` at every change and `telemetry` ten times a second, to every client that has said `hello`.

**Who may command.** One client at a time is the commander; the others may only read. A `hello` asks for the role `"command"` (the default) or `"watch"`. The first to ask for `"command"` gets it and keeps it until its connection closes. A second `hello` asking for `"command"` while it is held is not refused: the answer says `"role":"watch"`, and the client reads. A client with the role `watch` that sends `stand`, `sit`, `twist`, `pose` or `stop` gets the error `not_commander` and the message is dropped (it is never queued: the body does not see it). A `hello` sent again on the same connection is the keep-alive (below); it does not take the command from the client that holds it, and it is how a client that watches asks again. When the commander's connection closes, the next `hello` that asks for `"command"` is given it; a client that is already watching sends a new `hello` to ask again.

**What the commander's `hello` does to the body.** It opens the body's session. A session is what makes the body take messages and send telemetry: without one the body sends no telemetry and drops commands (so a client that only watches sees nothing until a commander has said `hello`: this is how `link.c` works). The session ends after 5 s without any message of the commander (see [the timing](#timing)); a new `hello` opens it again.

**The token.** `hello` carries `"token"`, a string of at most 64 characters. It is there to keep a device of the home network that was not meant to command from doing it by mistake; it is not encryption (the text goes in the clear: there is no TLS in version 1) and not a defence against someone who can read the network. The real body takes the token from its own settings at provisioning; no secret is in this repository. The emulated body accepts the fixed token `emu` (or the one given with `--token`). A missing or wrong token is answered with `bad_token`, and the connection stays open but is not a client until a good `hello` comes.

**The number of clients.** At most four connections at a time; a fifth is closed with the WebSocket code 1013.

## Messages of the server to the body

| Message | Members | Meaning |
|---|---|---|
| `hello` | `token` (string, optional), `role` (`"command"` or `"watch"`, optional) | Opens the session, as above; again within an open session it only shows that the server is there. |
| `stand` | | Stand up from `rest`. |
| `sit` | | Lie down and switch the torque off. After a fault it is refused until the cause has gone. |
| `twist` | `vx`, `vy` in m/s (forward, left); `wz` in rad/s (turn left); all three required | Walk at this velocity. **Valid for 0.5 s**: the body stops if no new `twist` comes. A twist of zeros stops the walk (the steps in progress are finished). |
| `pose` | `z` in m (height of the body above the floor), `roll`, `pitch`, `yaw` in rad; all four required | Height and tilt of the body, while it stands. It stays until the next `pose`. |
| `stop` | | Feet on the floor, now: a walk is stopped quickly. It is never queued behind other messages and it drops the `twist` messages that wait. It does nothing in the other states (it does not sit the body down). |

Ranges (a value outside is refused with `out_of_range`, and not clipped): `vx`, `vy` from -1.0 to 1.0 m/s; `wz` from -3.0 to 3.0 rad/s; `z` from 0.0 to 0.3 m; `roll`, `pitch`, `yaw` from -1.0 to 1.0 rad. These are the limits of the protocol, not of the robot: inside them the body limits the velocity to what the legs can do (the gait of version 1: 0.072 m/s forward or back, 0.060 m/s sideways, 0.279 rad/s of turn, silently, with no message), and a `pose` that the legs cannot make is refused by the body with the event `pose_refused` and the previous pose stays.

<!-- example: in ok -->
```json
{"t":"hello","v":1,"token":"emu","role":"command"}
```

<!-- example: in ok -->
```json
{"t":"stand","v":1}
```

<!-- example: in ok -->
```json
{"t":"twist","v":1,"vx":0.05,"vy":0.0,"wz":-0.1}
```

<!-- example: in ok -->
```json
{"t":"pose","v":1,"z":0.06,"roll":0.0,"pitch":0.05,"yaw":0.0}
```

<!-- example: in ok -->
```json
{"t":"stop","v":1}
```

<!-- example: in ok -->
```json
{"t":"sit","v":1,"note":"members that are not listed are ignored"}
```

## Messages of the body to the server

Every message of the body also carries `"t"` and `"v"`.

### `hello`, the answer to a `hello`

Every `hello` is answered, the keep-alive too.

| Member | Meaning |
|---|---|
| `time_us` | The clock of the body when it answered. Messages of the body come in the order of their time, so a client that has sent something and then a `hello`, and reads on until a message with a later time than the answer, has seen everything that the body made of what it sent before. |
| `role` | `"command"` or `"watch"`: what the client has been given. |
| `body` | The name of this body: `"emu"` for the emulated one. |

<!-- example: out hello -->
```json
{"t":"hello","v":1,"time_us":2500000,"role":"watch","body":"emu"}
```

### `state`

Sent at every change of `state`, of `moving` or of `fault`, and once when a session opens (if the body has already read its servos).

| Member | Meaning |
|---|---|
| `time_us` | The clock of the body. |
| `state` | One of `"rest"`, `"standing up"`, `"standing"`, `"walking"`, `"sitting down"`, `"fault"` (see [the states](#the-states)). |
| `moving` | `true` while the goals of the legs are moving: a sequence, a change of pose, a walk. |
| `fault` | The name of the cause while the body is in a fault or is sitting down because of one, else `null`: one of `servo_fault`, `bus_fault`, `tipped`. |

<!-- example: out -->
```json
{"t":"state","v":1,"time_us":3200000,"state":"standing","moving":false,"fault":null}
```

### `telemetry`

Ten times a second (every 0.1 s of the time of the body) while a session is open. The eight legs are always in the order `L1 R1 L2 R2 L3 R3 L4 R4` (front to back, left then right); the two buses are `A` and `B`.

| Member | Unit | Meaning |
|---|---|---|
| `time_us`, `state`, `moving`, `fault` | | As in `state`, so that one telemetry tells where the body is. |
| `voltage_v` | V | The lowest voltage read from a servo in the last cycle; `0.0` if none was read. |
| `hottest_c` | degrees C | The hottest servo; `0.0` if none was read. |
| `hottest_servo` | | Its number (11 to 83), `0` if none. |
| `contact` | 0 or 1, 8 values | `1` if the leg carries load (from the load of its servos). |
| `load` | thousandths, 8 values | The largest load of the three servos of the leg, in thousandths of the maximum torque (negative in the other direction). |
| `cycle_us` | us, 2 values | The time of the last control cycle on each bus: first read to last write. |
| `failed_packets` | 2 values | Answers lost or damaged on each bus, since the start. |
| `overruns` | | Control cycles that did not fit in their period (20 ms), since the start. |
| `sensors` | bit mask | Bit 0 (1): the feet have given a sample; bit 1 (2): the inertial sensor has. `0` on a body with no senses, and then every member below is zero (or `null`). |
| `pressure_kpa` | kPa, 8 values | The pressure of each foot over its zero; `0.0` until its zero is taken. |
| `foot_touch` | 0 or 1, 8 values | `1` if the foot touches the floor as sensed (for a foot whose sensor is not trusted, from the load of its servos). |
| `foot_trusted` | 0 or 1, 8 values | `1` if the sensor of the foot is trusted. |
| `foot_saturated` | 0 or 1, 8 values | `1` if the reading is at the end of the scale. |
| `cop_mm` | mm | The centre of pressure in the body frame (x forward, y left, the origin under the centre of the body), `[x, y]`; `null` if the pressures are too small to say it. |
| `roll_sensed_rad`, `pitch_sensed_rad` | rad | The attitude of the body from the inertial sensor. |
| `feet_age_us`, `imu_age_us` | us | The age of the last sample of the feet and of the inertial sensor; `null` if there is none yet. |

The senses are those of [task 2.18](tasks.md); [`body/README.md`](../../body/README.md#the-senses-sensesc-task-218) says how they are made.

<!-- example: out -->
```json
{"t":"telemetry","v":1,"time_us":3300000,"state":"standing","moving":false,"fault":null,"voltage_v":12.02,"hottest_c":31.0,"hottest_servo":22,"contact":[1,1,1,1,1,1,1,1],"load":[120,118,95,101,99,97,115,119],"cycle_us":[6600,6610],"failed_packets":[0,0],"overruns":0,"sensors":3,"pressure_kpa":[3.2,3.1,3.0,3.3,3.1,3.0,3.2,3.1],"foot_touch":[1,1,1,1,1,1,1,1],"foot_trusted":[1,1,1,1,1,1,1,1],"foot_saturated":[0,0,0,0,0,0,0,0],"cop_mm":[0.4,-0.2],"roll_sensed_rad":0.0021,"pitch_sensed_rad":-0.0013,"feet_age_us":12000,"imu_age_us":4000}
```

### `event`

An edge or a report of the body, sent once when it happens.

| Member | Meaning |
|---|---|
| `time_us` | The clock of the body. |
| `event` | One of the reports below. |
| `servo` | The number of the servo that caused it, `null` if none. |
| `bus` | The bus (0 is A, 1 is B), `null` if none. |
| `state` | The state of the body when it reported. |

| `event` | When |
|---|---|
| `stand_refused` | A `stand` that cannot be done: no valid angles from the servos yet, or the body is in a fault. |
| `sit_refused` | A `sit` in a fault whose cause has not gone. |
| `pose_refused` | A `pose` that the legs cannot make, or that came when the body does not stand. |
| `edge` | An edge was found while walking (the sensor for it is task 6.3). |
| `idle_timeout` | The body stood still for 300 s (no `twist`, no `pose`) and sat down. |
| `link_lost` | No message for 5 s: the body sits down. |
| `battery_low` | The voltage stayed under 10.2 V for 5 cycles: the body sits down. |
| `servo_fault` | A servo reports an error (too hot, overloaded, ...). |
| `bus_fault` | A bus does not answer for 3 cycles. |
| `tipped` | The sensed attitude has been beyond the limit long enough. |
| `imu_stale` | The inertial sensor gives no new samples. |
| `foot_no_floor` | A foot held in stance does not touch the floor. |
| `level_limit` | The levelling has reached what the legs can do and the body is still not level. |

A new report may be added within the version: a client treats a name it does not know as a report.

<!-- example: out -->
```json
{"t":"event","v":1,"time_us":9100000,"event":"servo_fault","servo":42,"bus":0,"state":"sitting down"}
```

### `error`

The answer to a text that was not taken, sent only to the client that sent it; the connection stays open.

| Member | Meaning |
|---|---|
| `code` | One of the codes below. |
| `field` | The member the code is about; absent if none. Only letters, digits and `_`. |

| `code` | Meaning |
|---|---|
| `bad_json` | Not one JSON object (also a binary frame, text after the object, a member twice). |
| `too_long` | More than 1024 bytes. |
| `too_deep` | The text nests more than 8 levels (it can only be in a member that is not known). |
| `unknown_message` | `t` is not a message that the server may send (`field` is `t`). |
| `unknown_version` | `v` is not `1` (`field` is `v`). Checked before `unknown_message`, so that a later version can say what it likes. |
| `missing_field` | `t`, `v` or a member the message needs is absent. |
| `bad_value` | A member of the wrong type, a `v` that is not an integer, a `role` that is not `command` or `watch`, a token longer than 64. |
| `out_of_range` | A number outside the ranges above. |
| `no_session` | A message before the `hello` of the connection, or, from the commander, after the session was closed by the body (5 s of silence): send a `hello` again. |
| `queue_full` | The body could not take the message now (its queue of 8 is full): send it again. |
| `not_commander` | A command from a client that has the role `watch`. |
| `bad_token` | The token of the `hello` is not the one of the body. |

A refusal that depends on the state of the body is not an `error`: the body takes the message, and answers with an `event` (`stand_refused`, `sit_refused`, `pose_refused`), or ignores it. A `twist` in a state other than `standing` and `walking`, a `stand` when it already stands or stands up, a `stop` when it does not walk: ignored, with no answer, since the next `state` already tells the client where the body is.

<!-- example: out error -->
```json
{"t":"error","v":1,"code":"out_of_range","field":"vx"}
```

<!-- example: in error unknown_version v -->
```json
{"t":"stand","v":2}
```

<!-- example: in error unknown_message t -->
```json
{"t":"dance","v":1}
```

<!-- example: in error out_of_range vx -->
```json
{"t":"twist","v":1,"vx":5.0,"vy":0.0,"wz":0.0}
```

<!-- example: in error missing_field wz -->
```json
{"t":"twist","v":1,"vx":0.05,"vy":0.0}
```

<!-- example: in error bad_value role -->
```json
{"t":"hello","v":1,"role":"boss"}
```

<!-- example: in error bad_json -->
```json
{"t":"stand","v":1
```

## The states

| State | The body... |
|---|---|
| `rest` | Lies on its belly, torque and power off. The state at the start. |
| `standing up` | Is raising itself, in a sequence of about 5 s. |
| `standing` | Stands. A `pose` is taken here. |
| `walking` | Steps. It enters it with a `twist` that is not zero, and leaves it, to `standing`, when the steps in progress are done after a `twist` of zeros, `stop`, or 0.5 s with no `twist`. |
| `sitting down` | Is lying down, after a `sit`, a lost link, a low battery, 300 s of standing still or a fault. |
| `fault` | Is lying down with the torque off, after a servo, a bus or a tip-over fault; `fault` in the messages names the cause. |

| From | On | To |
|---|---|---|
| `rest` | `stand` | `standing up`, then `standing` |
| `standing` | `twist` that is not zero | `walking` |
| `walking` | `stop`, a `twist` of zeros, or no `twist` for 0.5 s | `standing` |
| `walking` | an edge | `standing`, with the event `edge` |
| `standing up`, `standing`, `walking` | `sit`, no message for 5 s, a low battery, 300 s of standing still | `sitting down`, then `rest` |
| any but `rest` and `sitting down` | a servo or a bus fault | `sitting down`, then `fault` |
| any | a tip-over | `fault` |
| `fault` | `sit`, after the cause has gone | `rest` |

## Timing

| What | Value | Where it is kept |
|---|---|---|
| Telemetry | every 0.1 s, on a grid of the time of the body; a late one is not repeated | `body/src/link.c` |
| A `twist` | valid for 0.5 s from its arrival at the body; then the walk stops, once | `body/src/link.c` |
| The link | no message of the commander for 5 s (any message, a `hello` included): the body sits down with the event `link_lost`, and the session closes | `body/src/link.c` |
| Control cycle | 20 ms | `body/src/legs.c` |

So the server that walks the body sends a `twist` at least every 0.5 s (every 0.1 s to 0.25 s is the habit: `brodyctl` sends one with every telemetry) and, when it is not walking, a `hello` at least every 5 s (every 1 s is the habit). `brodyctl` and the emulator count in the time of the body, so a fast emulator does not make the client late. The 0.5 s of a velocity is counted from the moment the body takes the message, not from the moment the client sent it: the network adds to it. A connection that is lost is a link that is lost: after 5 s of silence the body sits down, and the commander role is free as soon as the connection is seen closed.

## What never changes inside version 1

- The names of the messages and of their members, their units and their meaning; the names of the states, of the reports and of the codes; the order of the legs and of the buses; the ranges above.
- The three times: 0.5 s, 5 s, 0.1 s.
- That a message with `"v":1` is read as described, and that one with another `v` is refused with `unknown_version` and nothing else.

What may be added without a new version: a member in a message of the body; a message of the body with a new name; a report; a state; a value of `fault`; a message of the server with a new name (an older body answers `unknown_message`; the server must be ready for it); an optional member in a message of the server. A client therefore ignores what it does not know. Version 2 is introduced when something that is listed as fixed has to change: the body then keeps answering `v` 1 to the clients that speak it for as long as it can, and says the version it speaks in its own `hello`. A client says the version it speaks in every message. bro pins the version of `client/` that it uses ([design](design.md#d6-the-server-talks-to-the-body-in-velocities)).

## Where the code differs from the draft of the design

The first draft was in [the design](design.md#the-body-protocol); the contract above follows the code of `body/`.

- The draft's `event` had `kind` and `detail`; the code has `event`, `servo`, `bus` and `state`.
- The draft's `gesture` is not in version 1: it is added by task 8.1 as a new message.
- The draft's telemetry listed "battery, attitude"; the body reports the lowest servo voltage and the roll and pitch from the inertial sensor; there is no percentage of the battery.
- The draft said that `stop` and the other messages are taken at any time; the link takes `stop` even without a session, but all of them need a `hello` here (the server layer asks for it first), and a session needs a commander.
- The draft left the second client open; here it reads and may not command, and the telemetry flows only while a commander's session is open.
- The draft's refusals; here a message that the state refuses is answered with an event or not at all, and the `error` is for texts and roles.
- The draft's limits of a velocity were not given; the body clips to the gait's limits and the protocol refuses what is beyond 1 m/s, 3 rad/s.
