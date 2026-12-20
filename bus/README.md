# bus

C library: the driver of the servo bus ([design D11](../docs/campaign/design.md#d11-the-driver-of-the-servo-bus-is-ours)). Portable C11, no heap, no input/output, written for this project (the maker's Arduino library is under the GPL and is not used, read or copied; the packets are those of the maker's Python library, checked byte for byte by `emu/tests/test_bus_driver.py`).

Files: `include/brody/bus.h` (the API), `include/brody/sts.h` (register addresses, instruction codes, error bits), `src/bus.c` (transactions, then the goals and states of the servos). Tests: `make -C bus test` (sanitizers on) and `emu/tests/test_bus_driver.py` (against the fake servos).

## The idea: nothing waits

The driver never reads a clock, never touches a port and never sleeps. One `brody_bus` (a struct of 1,300 bytes or so, fixed buffers, owned by the caller) is one bus. The caller does four things, in any order, as often as it likes:

1. **starts** a transaction when the bus is not busy;
2. **takes the bytes to send** (`brody_bus_tx_take`) and puts them on the serial port;
3. **gives the bytes that have arrived** (`brody_bus_rx`), in pieces of any size;
4. **polls** (`brody_bus_poll`): busy, done, or failed.

Every call that matters for time is given `now_us`, a 64-bit count of microseconds from any start. Timeouts are computed from it. Because nothing blocks, one loop can run two buses (or twenty) on the same clock without threads: that is how the 50 Hz control loop of task 2.12 runs both buses at the same time.

```c
brody_bus_init(&bus, &cfg);                         /* baud, answer delay, margin, quiet time, echo */
brody_bus_write_goals(&bus, ids, goals, 12, now);   /* one sync write: 104 bytes for 12 servos */
while (brody_bus_poll(&bus, now) == BRODY_BUS_BUSY) {
    n = brody_bus_tx_take(&bus, buf, sizeof buf, now);   /* what to put on the wire */
    if (n) port_write(buf, n);
    n = port_read(buf, sizeof buf);                      /* what has arrived (may be 0) */
    brody_bus_rx(&bus, buf, n, now);
    now = clock_us();                                    /* or: sleep until brody_bus_next_poll() */
}
```

## The life of a transaction

| Call | What goes on the wire | Answers |
|---|---|---|
| `brody_bus_ping(id)` | ping | one |
| `brody_bus_read(id, addr, len)` | read | one, with `len` bytes |
| `brody_bus_write(id, addr, data, len)` | write | one, none for the broadcast number 254 |
| `brody_bus_sync_write(addr, len, ids, data, n)` | one packet for `n` servos | none |
| `brody_bus_sync_read(addr, len, ids, n)` | one request | one from each, in the order of the list |
| `brody_bus_write_goals(ids, goals, n)` | sync write of acceleration, goal position, time and speed (7 bytes each) | none |
| `brody_bus_read_states(ids, n)` | sync read of position, speed, load, voltage and temperature (8 bytes each) | one from each |

A start returns `BRODY_BUS_OK`, `BRODY_BUS_ERR_BUSY` (another transaction runs; it is not touched) or `BRODY_BUS_ERR_BAD_ARGS`. It clears the bytes left over from the last transaction, so after an error the next one is clean. The state is then BUSY until the transaction ends:

- **no answer expected** (sync write, broadcast write): DONE when the bytes taken have left the port at the baud rate (`tx_end`). If the bytes are never taken, FAILED with TIMEOUT.
- **answers expected**: the answers are looked for in the bytes received each time the poll sees new ones; the transaction ends as soon as every servo has a final answer (good, damaged, or with an error byte), and at the latest at the deadline. The deadline is counted from the moment the last byte of the request was taken: the bytes of the request at the baud rate, plus for each answer the delay of the servo and the bytes of the answer, plus the margin. A silent servo therefore costs the margin and nothing more.
- bytes that arrive while no transaction runs, or before the request has been taken, are thrown away; so is the echo of our own bytes when `echo` is set (the fake wire's default is no echo; a plain wired-OR line has one).

Results, valid when DONE or FAILED: `brody_bus_error()` (the first servo that is not OK), and for each servo of the list `brody_bus_result_status(i)`, `brody_bus_result_servo_error(i)` (the bits of the error byte) and `brody_bus_result_data(i, &len)`. For a sync read one silent or damaged servo does not hide the others: each has its own status and its own bytes. The state is DONE if all are OK, FAILED otherwise. `brody_bus_get_state(i, &state)` decodes the 8 bytes of `read_states` (position and speed as sign and size in bit 15, load in bit 10, voltage in 0.1 V, temperature in degrees).

## The error codes

| Code | Meaning |
|---|---|
| `BRODY_BUS_OK` | clean answer, error byte zero |
| `BRODY_BUS_ERR_BUSY` | a transaction was started while another runs |
| `BRODY_BUS_ERR_BAD_ARGS` | a number above 253 (254 only for a write), a length of 0 or above 32, an empty or duplicated list, more than 16 servos, a sync write above 250 bytes |
| `BRODY_BUS_ERR_TIMEOUT` | no byte of this servo's answer in time (or the request was never taken) |
| `BRODY_BUS_ERR_BAD_CHECKSUM` | the answer is complete and damaged (the checksum, or the length byte) |
| `BRODY_BUS_ERR_SHORT` | the answer began and stopped before its end |
| `BRODY_BUS_ERR_WRONG_ID` | a whole answer from a number that was not asked (single transactions) |
| `BRODY_BUS_ERR_FRAMING` | bytes arrived and none is the start of an answer (no `FF FF` header; single transactions) |
| `BRODY_BUS_ERR_SERVO` | the answer is good and its error byte is not zero: the bits are in `servo_error` (`BRODY_STS_ERR_*`), the data is there |

What the driver cannot tell: in a sync read, the answers come one after the other in one stream, with no timing in it. A servo whose answer is cut short in the middle of the stream is therefore reported as BAD_CHECKSUM (the bytes of the next servo follow it), and only the last servo of a list can be reported SHORT. The other servos are read all the same.

**The quiet time.** After a damaged, cut, wrong or unframed answer a half packet may be on the line, and the servos keep it in their buffer until the line has been silent for a while; a request sent at once is swallowed by it (found with the fake servos: the whole next cycle was lost). `recover_us` in the config is that silence: after such a failure `brody_bus_tx_take` gives nothing until `recover_us` has passed (`brody_bus_next_poll` says when), and the deadline is counted from the real start. The fake servos drop a half packet after 1 ms (an estimate of the emulator, `RX_GAP_US`); the tests use 1.2 ms. The real value is for task 5.2 to measure. A silent servo leaves nothing on the line and costs no quiet time.

## Sizes

`brody_bus` holds a 256-byte transmit buffer (a packet has at most 250 bytes), a 640-byte receive buffer (16 answers of 38 bytes; more is dropped) and the results (16 servos of up to 32 bytes): `brody_bus_size()` says the total. At most 16 servos and 32 bytes for each servo in one transaction. Two buses are two structs.

## The serial port, in task 5.2

The driver has no serial port: the caller's loop is the port. On the PC (task 2.11) the loop is the Python pump of `emu/tests/test_bus_driver.py`: it hands the bytes of `tx_take` to the host end of the fake wire, hands what the wire has delivered to `rx`, and moves the virtual clock from event to event. On the ESP32-S3 (task 5.2) it is the 50 Hz task of the control loop, one UART for each bus:

- `tx_take` goes to the UART's transmit FIFO or its DMA buffer, and the half-duplex adapter is switched to transmit while it sends and back to receive when the last bit has left (or the adapter's buffer does it by itself, as on the Waveshare board; the adapter does not echo, so `echo` is 0; with a plain wired-OR line `echo` is 1);
- the receive FIFO is drained into `rx` at each pass of the loop (a pass at least every 100 us, or the UART's receive interrupt copies into a ring buffer that the loop reads);
- `now_us` is the 64-bit timer of the chip (`esp_timer_get_time`);
- `answer_delay_us`, `margin_us` and `recover_us` come from the parameter file where they exist and otherwise from what task 5.2 measures; `baud` is 1,000,000.

Nothing in `bus/` changes for that: the files in `src/` use only `memcpy` and `memset`.
