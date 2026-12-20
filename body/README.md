# body

C library: the control loop, the protocol messages, the watchdogs. Portable C11, no heap, no input/output, `float` only; the same files run on the PC (in the emulator) and, later, on the ESP32-S3.

Task 2.12 of [the plan](../docs/campaign/tasks.md) filled it with the two halves below; 2.8 adds the JSON text of the protocol on top of the message structs, 5.7 the protections that need the real robot.

```
 server --msg_in--> [ link ] --commands (brody_event)--> [ legs ] --bytes--> bus A, bus B
        <-msg_out--         <--status (brody_legs_status)--       <--bytes--      power switch
                                     |                                |
                                 body/src/link.c               body/src/legs.c + core/ + bus/
```

## The border with the machine (`include/brody/msg.h`, `brody_machine`)

The whole of what the body asks of what it runs on; nothing else is called.

| Function | Meaning | Controller | Emulator |
|---|---|---|---|
| `bus_send(user, bus, data, len)` | send bytes on bus 0 (A) or 1 (B); does not wait | UART | fake wire |
| `bus_recv(user, bus, out, max)` | take the bytes that have arrived; does not wait | UART | fake wire |
| `now_us(user)` | the time, microseconds from any start | timer | virtual clock |
| `power(user, on)` | the power of the servos | pin to the leg hub | fake leg hub |
| `send(user, msg)` | a message to the server (the machine copies it) | WebSocket | the world's timeline |

The server's messages go the other way, pushed in: `brody_body_push(body, &msg)`. The machine calls `brody_body_run(body)` whenever time has passed or bytes have arrived; it returns the time at which the body next wants to be called, so that the emulator jumps its clock and a chip can sleep. Nothing waits or loops on a read. At the start the power is off; `brody_body_size()` lets the emulator allocate the struct through `ctypes`.

## Messages (C structs; JSON is task 2.8)

In (`brody_msg_in`): `hello` (opens the session), `stand`, `sit`, `twist` (m/s, rad/s), `pose` (m, rad), `stop`. Out (`brody_msg_out`): `state` (at every change of state, `moving` or fault, and to a new session), `telemetry` (ten times a second while a session is open: lowest servo voltage, hottest servo, the contact and the load of each leg, the cycle time of each bus, counts of failed packets and overruns), `event` (the reports of the core and the faults: `BRODY_REPORT_*`, with the servo and the bus when there is one). A message before `hello` is refused (`-1`), except `stop`.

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
- The numbers are in `[bodyctl]` of `params/robot.toml` (generated into `params.h`); each says if it is from the design, the servo's data sheet, an estimate or a choice.

## What crosses between the two halves

Down: the events of the core (`brody_event`, in millimetres), through `brody_link`'s `command` callback; on one controller a function call, on two a serial line with one small message each. Up: `brody_legs_status`, a plain struct (state, `moving`, torque, power, the cause of a fault, the last report with a sequence number, the readings, the cycle times, the counters), given to `brody_link_status` after every run of the legs. Nothing else is shared.

## Tests

`make -C body test` (under the address and undefined-behaviour sanitizers): `body_link` (the link alone on a scripted clock: units, `stop` ahead of the queue, the watchdogs at 0.5 s and 5 s and not before, ten telemetry a second), `body_legs` (the legs on a small scripted machine with canned answers: power before torque, goals before torque, a cycle every 20 ms, a bus fault after three silent cycles, the mask of the joints read reaches the core and a silent joint keeps its last angle, a hot servo). The rest, against fake servos on fake wires, is `emu/tests/test_body.py`.
