# emu

The emulator: fake servos, buses and floor, scenarios, runs. `brodylib.py` loads the real C code (built as `build/libbrody.so`) into Python; `make -C emu shared` builds it. The site is in `site/`, the tests in `tests/`.

## The format of a run

A run is a folder with `run.json`, `trace.json` and `console.log`; the contract is [`docs/campaign/run-json.md`](../docs/campaign/run-json.md) (task 2.9).

```
python emu/check-run-json.py RUN_DIR              # exit 0 if valid, else one line for each problem, naming the field
python emu/check-run-json.py --same RUN_A RUN_B   # exit 0 if the runs are the same outside the volatile fields
python emu/site/make-fixture.py OUT_DIR --variant walk   # a synthetic run, for the tests of the site
```

Standard library only. The tests are `emu/tests/test_contract.py`, part of `make check`.

Filled by tasks 2.10 (fake servos, below), 2.12 (the emulated body), 2.16 (live) of [the plan](../docs/campaign/tasks.md).

## The fake servos and the fake bus (task 2.10)

| File | What it is |
|---|---|
| `clock.py` | The virtual clock: whole microseconds, moved only by the emulator, with scheduled events (`run_until`, `run_next`). Nothing in the fakes reads the clock on the wall. |
| `bus.py` | One half-duplex wire. A byte takes 10 bits at the baud rate of the model (10 us); every device hears every byte when it has gone; bytes of two devices that overlap in time are damaged (the XOR of the two, then a fixed mask). The wire counts bytes, packets and damaged bytes, keeps the log of what was heard (the thing two runs with one seed must agree on) and measures an exchange (`exchange_begin()`, `exchange_end()`). `Wire.host` is the host end: `write()` queues bytes from the present time behind the host's own earlier bytes, `read()` returns what has arrived, nothing waits. It does not hear its own bytes by default (`hear_own=False`): the bus adapter is a buffer that does not echo, and the maker's library does not skip an echo. |
| `servo.py` | The fake STS3215: the memory table, the packets (ping, read, write, reg-write and action, sync write, sync read), the motor, the load, the protections, the heat. `build_servos()` makes the 24 of the model; `start_stepping()` steps them every 1 ms of virtual time. |
| `faults.py` | Faults by time or by call: a silent servo, a leg without power, a noisy line, a low supply voltage, a servo at its temperature limit. |
| `ftport.py` | The port for the maker's Python library: a `PortHandler` subclass whose serial object is the host end of a wire and whose clock is the virtual one. |

The maker's library is copied unchanged under [`third_party/FTServo_Python`](../third_party/FTServo_Python/README.md); `tests/test_ftservo_unchanged.py` fails if a file is edited. The adapter does not patch it: `VirtualPortHandler` overrides `setupPort` (no real serial port) and `getCurrentTime` (the library counts its timeouts in ms; here they are virtual ms). `VirtualSerial.read()` moves the virtual clock to the next event, and no further than the end of the library's own timeout, so a silent servo costs the library its timeout in virtual time and nothing on the wall.

**Real in the fake servo** (checked against the library by `tests/test_servo.py`): the addresses, widths and signs of the registers, the bytes of every packet and the checksum (a wrong one is ignored, a packet for another number is ignored), the broadcast number (writes reach every servo, nobody answers), the answer of the error byte, the lock of the EPROM, the sign-magnitude of position and speed; every number of the servo (stall torque, no-load speed, currents, limits, protection times, supply range, thermal constants) comes from `model.json`.

**Estimates** (named constants marked `estimate`, or marked so in the parameter file): the answer delay (0.3 ms, in the model) and the rule that servo k of a sync read starts one delay after the end of the answer before it; the thermal constants and the winding resistance (model); the model number 777; the unit of the acceleration register (100 steps/s^2), of the current register (6.5 mA) and of the load register (0.1 % of the maximum torque); the address 65 of the status byte; the torque that a limp joint resists (0.3 kg.cm); how fast a joint yields above the stall torque (in proportion to the excess, up to the no-load speed); a goal time that wins over the goal speed; a protection that switches the torque off and is cleared by a new position command; the temperature trip clearing below the operating maximum; a gap of 1 ms that makes a servo drop a half packet. The temperature of a run is good for comparing two gaits, not for saying how hot a servo gets.

Not in the fake servo: the play of the gears, the voltage drop under load (the emulator gives the supply voltage to each servo), the baud-rate register (stored, not obeyed), wheel mode, reset and offset calibration.

## The world of the body (task 2.12)

`world.py` is the loop of the emulator: one virtual clock, the two fake wires, the 24 fake servos, the fake leg hub (the switch of the servos' power and a fuse for each leg) and the C body of `body/`, loaded through `brodylib.py` with its five functions as `ctypes` callbacks. The clock goes from event to event: a byte arriving, the servos' step every 1 ms, the floor's step every 5 ms, the time the body asked for, and the body is also called 100 us after bytes reach its port (an estimate of the interrupt). A minute of standing takes about 3 s of real time. Nothing reads the clock on the wall: the same script gives the same bytes on both wires.

```python
w = world.World()                   # servos on their belly, power off
w.send("hello", version=1); w.keep_alive(); w.send("stand")
w.run_while(lambda w: w.state() == "standing", limit_s=15)
w.send_at(t_us, "twist", vx_m_s=0.05)
w.faults.silence(33); w.blow_fuse(3); w.faults.noise("A", 0.0002, rng=w.rng)
w.run_for(60)
```

What it records, for the run writer: `w.timeline` (the messages in and out, the power switch; `w.all_timeline()` adds the scripted faults) and `w.series` (every 50 ms: state, voltage, torque, power, overruns, the exchange of each bus counted on the wire, the failed packets of each bus, and load, current, temperature and position of each servo). `w.wire_bytes()` is the bytes of both wires with their times.

**The hook for the floor.** `World(floor=f)`: `f(angles)` is called every 5 ms of virtual time with the 24 joint angles in radians as the servos really are, index `3 * leg + joint` (the order of `brody_legs[]`, the same as the core's). It returns `None`, or 24 torques in kg.cm (positive towards larger positions), set with `Servo.set_external_torque` on joint `3 * leg + joint`. With no floor the servos carry no load.

**Two things made faster, and checked.** `FastWire` is `bus.Wire` at the cost of a packet and not of a byte (about 1.7 million bytes in a minute): the same timing, collisions, noise, counters and exchange measure, a packet delivered once at the end of its last byte, the servos not hearing one another's answers, and the packets of the host framed once for the 12 servos of a wire. `test_fast_wire_is_the_plain_wire` runs the same traffic (with a silent servo, a collision and noise) on both wires and compares the bytes, the counters and every servo's table. A servo that has nothing to do (at its goal, no load, no protection running) is stepped every 20 ms, and wakes at once when it is written to or touched (`World(sleepy_servos=False, fast=False)` turns both off).
