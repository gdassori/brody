# body

C library: the control loop, the protocol messages, the watchdogs. Portable C11, no heap, no input/output, `float` only; the same files run on the PC (in the emulator) and, later, on the ESP32-S3.

Task 2.12 of [the plan](../docs/campaign/tasks.md) filled it with the two halves below; task 2.8 added the JSON text of the protocol on top of the message structs (`codec.c`, below), 5.7 the protections that need the real robot.

```
 server --msg_in--> [ link ] --commands (brody_event)--> [ legs ] --bytes--> bus A, bus B
        <-msg_out--         <--status (brody_legs_status)--       <--bytes--      power switch
                                     |                                |
                                 body/src/link.c               body/src/legs.c + core/ + bus/
```

## The border with the machine (`include/brody/msg.h`, `brody_machine`)

The whole of what the body asks of what it runs on; nothing else is called. The first five are asked of every machine; `sense` (task 2.18) may be left null, and the body then behaves exactly as it did before it existed (a test holds the bytes it puts on the buses and every old field it sends to a hash taken from the body before the senses).

| Function | Meaning | Controller | Emulator |
|---|---|---|---|
| `bus_send(user, bus, data, len)` | send bytes on bus 0 (A) or 1 (B); does not wait | UART | fake wire |
| `bus_recv(user, bus, out, max)` | take the bytes that have arrived; does not wait | UART | fake wire |
| `now_us(user)` | the time, microseconds from any start | timer | virtual clock |
| `power(user, on)` | the power of the servos | pin to the leg hub | fake leg hub |
| `send(user, msg)` | a message to the server (the machine copies it) | WebSocket | the world's timeline |
| `sense(user, out)` | **optional**: fill a `brody_sense` with the latest readings of the senses and their time; does not wait | the converters of the feet and the inertial sensor | the fake senses (`emu/senses.py`) |

`brody_sense` (`msg.h`) is a plain C struct, single precision, no pointers: `foot_counts[8]` (the raw signed 24-bit counts of the converter, one for each foot in the order of `brody_legs[]`), `foot_seq` (a counter that grows by one for each new sample of the eight together; 0 means none yet) and `foot_time_us` (the time of the machine at which it was taken); `roll_rad`, `pitch_rad`, `yaw_rad`, `rate_rad_s[3]` (turn rates about x, y, z), `gravity[3]` (a unit vector, the direction of gravity in the body axes: 0, 0, -1 when level), `imu_seq` and `imu_time_us`. The body calls `sense` at every run and uses the counters: the control period is 20 ms and the feet give a sample every 25 ms, so some runs see no new sample.

The server's messages go the other way, pushed in: `brody_body_push(body, &msg)`. The machine calls `brody_body_run(body)` whenever time has passed or bytes have arrived; it returns the time at which the body next wants to be called, so that the emulator jumps its clock and a chip can sleep. Nothing waits or loops on a read. At the start the power is off; `brody_body_size()` lets the emulator allocate the struct through `ctypes`.

## Messages (C structs; the JSON text is `codec.c`)

In (`brody_msg_in`): `hello` (opens the session), `stand`, `sit`, `twist` (m/s, rad/s), `pose` (m, rad), `stop`. Out (`brody_msg_out`): `state` (at every change of state, `moving` or fault, and to a new session), `telemetry` (ten times a second while a session is open: lowest servo voltage, hottest servo, the contact and the load of each leg, the cycle time of each bus, counts of failed packets and overruns; and, when the machine has senses: `sensors` (bit 0 the feet, bit 1 the inertial sensor have given a sample), `pressure_kpa[8]` over the zero, `foot_touch[8]` as sensed, `foot_trusted[8]`, `foot_saturated[8]`, the centre of pressure `cop_x_mm`, `cop_y_mm` with `cop_valid`, `roll_sensed_rad`, `pitch_sensed_rad`, and `feet_age_us`, `imu_age_us`; all zero when it has none), `event` (the reports of the core and the faults: `BRODY_REPORT_*`, with the servo and the bus when there is one). A message before `hello` is refused (`-1`), except `stop`.

## The JSON text (`codec.c`, task 2.8)

[`include/brody/codec.h`](include/brody/codec.h) turns one JSON text of the server into a `brody_msg_in` (`brody_codec_decode`: it returns 0 or an error code of [the contract](../docs/campaign/body-protocol.md#error), and names the member) and a `brody_msg_out` into the text of the body (`brody_codec_encode`, `brody_codec_encode_error`, `brody_codec_encode_hello`: into a buffer of the caller, returning the length or 0 if it does not fit). The same file is in the firmware and in the emulator (`emu/bodycodec.py` calls it through `ctypes`). It follows the rules of the library: no heap, no input or output, single precision, and no `snprintf` or `strtod` (the numbers are read and written by hand, as `tools/check-symbols.py` allows no more than the list it has). What it holds to:

- **Bounded.** A text longer than 1024 bytes is refused (`too_long`) before it is read; the work is one pass over the bytes, with no recursion but the skipping of members it does not know, at most 8 levels deep (`too_deep`); a string that is longer than its place (`t`, `role`, a token of 64) is cut, and refused when the member is one that the message needs. No read goes past `len`, no write past `cap`; the text need not end in a NUL.
- **Strict.** One object and nothing after it; the grammar of the numbers of JSON (no `+1`, no `01`, no `NaN`); a member twice is refused; a number too large is an infinity and is then out of range, not read as something else; every value is checked against the ranges of the contract before a `brody_msg_in` is made, so a velocity beyond 1 m/s never reaches the link.
- **Forgiving only where the contract says.** Members it does not know are read past; the version is checked first (`unknown_version`), then the name (`unknown_message`).

Tests: `codec_test.c` (every message there and back, the refusals with their codes, the limits of the text, the depth, the buffer to the byte, the numbers) and `codec_fuzz.c` (400,000 random and damaged texts, each in a block of exactly its length, and 100,000 random messages out into buffers of random size, under the sanitizers: what is taken is inside the ranges, what is written reads back as an object). The examples of the contract page are checked against the same code by `emu/tests/test_protocol_doc.py`.

## The senses (`senses.c`, task 2.18)

The pressure of the eight feet (a rubber bulb on each foot, a hose, one sensor each on the body) and the attitude of the body ([D13](../docs/campaign/design.md#d13-the-senses-are-in-the-software-before-they-are-in-the-hardware)). `senses.c` knows nothing of the machine: it is given the readings, the time, and what the control loop knows (the feet that the core says carry nothing, the load of the servos, where the feet are). Counts become kPa with `BRODY_FEET_COUNTS_PER_KPA`.

- **The zero.** Each foot has a zero, the reading of the sensor with no load. It is taken again whenever the core says that the foot carries nothing (`air_mask` of `brody_core_out`: a swing or a landing of a gait, a foot lifted in the standing-up and sitting-down sequences, the body on its belly) and never while the foot carries. The servos lag the core, so a foot is taken as free only after `zero_delay` (0.15 s) in the air, the zero follows the reading with a time constant of `zero_tau`, and a reading more than the touch threshold above it is kept out of it (for at most `zero_refuse`, then the zero was wrong). A slow drift or a warm hose therefore does not matter: the zero is that of the last swing.
- **Touch.** On above 1.5 kPa over the zero, off below 0.8 (`touch_on`, `touch_off`): a hysteresis. A reading at the end of the scale (the 40 kPa of the sensor) is marked `foot_saturated` and counts as touch.
- **Centre of pressure.** The pressures over their zeros weigh the places of the feet in the body frame (from the angles read and the kinematics of the core), in millimetres, x forward, y left. Valid only when the sum is above `cop_min_sum`. A foot whose sensor is not trusted counts as the mean of the feet felt to touch, when its servos say that it carries.
- **A sensor that is not trusted.** A foot that should carry (the core stands or walks and does not say that the foot is in the air), whose servos say that it carries (`contact`) and whose pressure stays below the touch threshold, for `distrust_time` (1 s) in all, is not trusted: from then on its touch is taken from the load of its servos. It is trusted again after a swing, once its pressure touches again for `retrust_time` in the next stance. The time is counted from the moment the pressure is below the threshold, not from the cause: a hose that leaks with a time constant of 0.5 s takes about 1.2 s to fall below 1.5 kPa, and the second counts after that (measured 2.7 s from the start of the leak, in `emu/tests/test_senses.py`).
- **Attitude.** Roll and pitch of the inertial sensor are passed on, and the core uses them (task 2.19: the turned-over fault, the levelling on a slope; see `core/README.md`). The ages of both senses are in the telemetry.

The numbers are in `[feet]` and `[imu]` of `params/robot.toml`, each marked as a datasheet fact, an estimate or a choice.

## Link (`link.c`)

Converts units (m/s to mm/s, m to mm; the core works in millimetres), queues the messages (8), and keeps the clocks, on the time the machine gives:

- a `twist` is valid for 0.5 s from its arrival; then the core gets the twist-timeout event, once;
- no message for 5 s while a session is open: the link-lost event, once; the session closes and needs a new `hello`;
- `stop` is never queued behind others: it goes down at once, and drops the twists still waiting;
- telemetry on a grid of 0.1 s.

It knows nothing of buses or servos.

## Legs (`legs.c`)

The control loop, every 20 ms (`BRODY_CONTROL_PERIOD_MS`): start the read of position, speed, load, voltage and temperature of the 12 servos on each bus, both at once; when both are finished, turn steps into angles, raise the events the readings call for, step the core, turn its goals into steps and write them on both buses. A cycle takes about 6.6 ms on each bus (measured in the emulator, byte by byte). A cycle that does not fit in its period is counted (`overruns`) and reported in the telemetry, and the next one starts at once.

- **Power and torque.** At rest the power is off and nothing is read. A `stand` switches the power on and waits `power_wake_time` for the servos; the angles are read, and then the core is given the `stand` (it refuses to start without valid angles). When the core turns the torque on, the goals are written first and the torque-enable register after them, so nothing jumps; when it turns it off, the register is written to all servos, and at rest, after that write, the power goes off. In a fault the power stays on.
- **Faults.** A servo whose status has the overheat, overload or over-current bit, or whose temperature is at the operating maximum of the servo (60 C), raises the servo-fault event. A servo with no good answer for `bus_fault_cycles` cycles in a row raises the bus-fault event (so a leg without power, three servos, is a bus fault; one damaged packet is only counted). The lowest voltage below `battery_low_voltage` for `battery_low_cycles` cycles raises the low-battery event. When every servo has answered and none is hot for `fault_clear_cycles` cycles, the fault-cleared event is raised, and only then does the core accept a `sit` in a fault. The core does the rest (sits down, ends in `fault`, refuses `sit` while the cause is noted).
- **What the core is told about the readings.** In every period `brody_core_in` carries the 24 angles and `read_mask`, one bit for each joint (bit 3 * leg + joint) that answered in this period; `valid` stays "all 24 answered". A joint that did not answer keeps the last angle that was read for it (`l->angle[]`, never reset to zero), so the core always has an angle to hold. Nothing is guessed in the core: a caller that has no information sends 0 and the core then treats every leg alike (the plain lowering of a fault). The core uses the mask in the sitting down after a bus fault: a leg with a silent femur or tibia takes its foot off the floor before the body goes down (`core/README.md`, "A joint that does not answer"). A servo fault (a servo that answers but is hot or overloaded) is not a silent joint: the mask is full.
- **What the core is given of the senses (task 2.19).** After each look at the senses `body.c` hands the status to the control loop (`brody_legs_set_senses`), and in every period `brody_core_in.senses` carries the touch and the trust of each foot, roll and pitch, and the ages of both, grown to the moment the core is stepped (the age of the look plus the time since it). A machine with no `sense` gives an all-zero status and the core behaves as it did before the senses. The reports that the core raises with them are sent as events: `tipped` (also the `fault` field of the state message, until the body is at rest), `imu_stale`, `level_limit`, and `foot_no_floor`, whose `servo` and `bus` are the first servo of the leg and its bus (the leg has no number of its own in the message).
- The numbers are in `[bodyctl]` of `params/robot.toml` (generated into `params.h`); each says if it is from the design, the servo's data sheet, an estimate or a choice.

## What crosses between the two halves

Down: the events of the core (`brody_event`, in millimetres), through `brody_link`'s `command` callback; on one controller a function call, on two a serial line with one small message each. Up: `brody_legs_status`, a plain struct (state, `moving`, torque, power, the cause of a fault, the last report with a sequence number, the readings, the cycle times, the counters, and the feet that carry nothing), given to `brody_link_status` after every run of the legs, and `brody_senses_status`, given to `brody_link_senses`. Nothing else is shared.

## Tests

`make -C body test` (under the address and undefined-behaviour sanitizers): `body_link` (the link alone on a scripted clock: units, `stop` ahead of the queue, the watchdogs at 0.5 s and 5 s and not before, ten telemetry a second), `body_legs` (the legs on a small scripted machine with canned answers: power before torque, goals before torque, a cycle every 20 ms, a bus fault after three silent cycles, the mask of the joints read reaches the core and a silent joint keeps its last angle, a hot servo). `body_codec` and `body_codec_fuzz` (the JSON text, see above), `body_senses` (the senses alone on made-up readings: the hysteresis of the touch, a drift of 2 kPa over 10 s of walking that gives no false touch because the zero is taken at each swing, the centre of pressure of equal pressures on symmetric feet at the centre within 0.5 mm, the end of the scale, the trust in a sensor, the ages), `body_nosense` (a machine with no `sense`, and one with it, put the same bytes on the buses and send the same old fields, as a hash taken before the senses; the new fields are zero without sensors). The rest, against fake servos on fake wires, is `emu/tests/test_body.py` and, for the senses on the floor, `emu/tests/test_senses.py`.
