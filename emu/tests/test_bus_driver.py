"""The C driver of the servo bus (bus/), loaded through ctypes, against the fake servos and the fake
wires, and against the maker's library (task 2.11).

The driver does no input or output and never waits. `Pump` is the small piece of Python that plays
the part of the serial port: it moves bytes between a `brody_bus` and the host end of a fake wire as
the virtual clock advances. One loop (`run`) pumps any number of buses on the same clock: no threads.
"""
import pathlib
import random
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import brodylib as bl  # noqa: E402
import servo as servo_mod  # noqa: E402
from test_servo import BUSES, BYTE_US, DELAY_US, MODEL, World  # noqa: E402  (the world of 24 fake servos)
import scservo_sdk as sdk  # noqa: E402

IDS_A, IDS_B = BUSES["A"], BUSES["B"]
BAUD = MODEL["bus"]["baud"]
MARGIN_US = 500
RECOVER_US = 1200  # a little more than the silence after which a fake servo drops a half packet (RX_GAP_US)

LEG_4 = [41, 42, 43]


@pytest.fixture
def world():
    return World()


# --- the pump: the serial port under the driver ------------------------------------------------------
class Result:
    """What a finished transaction left."""

    def __init__(self, now, state, bus):
        self.time, self.state = now, state
        self.statuses = bus.statuses()
        self.error = bus.error()
        self.data = [bus.data(i) for i in range(bus.count())]
        self.states = [bus.state(i) for i in range(bus.count())]
        self.servo_errors = [bus.servo_error(i) for i in range(bus.count())]


class Pump:
    def __init__(self, world, name, echo=0, margin_us=MARGIN_US):
        self.world, self.name = world, name
        self.wire = world.wires[name]
        self.bus = bl.Bus(BAUD, DELAY_US, margin_us, RECOVER_US, echo)
        self.running = False
        self.sent = []  # the packets taken from the driver, as bytes
        self.finished = []  # a Result for each transaction
        self.started_at = None
        self.deadline = None

    def start(self, fn):
        """fn(bus, now) starts a transaction. The bytes go out at once."""
        now = self.world.clock.now
        assert fn(self.bus, now) == bl.BUS_OK
        self.running, self.started_at, self.deadline = True, now, self.bus.deadline()
        self.step()

    def step(self):
        """Move what can move now. Returns the state of the bus."""
        if not self.running:
            return bl.BUS_IDLE
        now = self.world.clock.now
        data = self.bus.tx_take(now)
        if data:
            self.sent.append(data)
            self.wire.host.write(data)
        self.bus.rx(now, self.wire.host.read())
        state = self.bus.poll(now)
        if state != bl.BUS_BUSY:
            self.running = False
            self.finished.append(Result(now, state, self.bus))
        return state


def run(world, pumps, plans=None):
    """One loop for all the buses on the same virtual clock. `plans[pump]` is a list of functions
    that start transactions, one after the other, each as soon as the bus is free. Returns when every
    plan is done and every bus is idle."""
    plans = {p: list(fns) for p, fns in (plans or {}).items()}
    clock = world.clock
    for _ in range(1000000):
        for p in pumps:
            p.step()
            if not p.running and plans.get(p):
                p.start(plans[p].pop(0))
        busy = [p for p in pumps if p.running]
        if not busy:
            return
        t = min(p.bus.next_poll() for p in busy)
        nxt = clock.next_time()
        if nxt is not None:
            t = min(t, nxt)
        clock.run_until(max(t, clock.now))
    raise AssertionError("the loop did not end")


def do(world, pump, fn):
    run(world, [pump], {pump: [fn]})
    return pump.finished[-1]


def read_states(ids):
    return lambda bus, now: bus.read_states(now, ids)


def goals_for(ids, k=0):
    return [(5 + i, 1000 + 50 * i + k, 0, 800 + i) for i in range(len(ids))]


def write_goals(ids, goals):
    return lambda bus, now: bus.write_goals(now, ids, goals)


def table_block(servo):
    return bytes(servo.table[56:64])


def decode(block):
    sm = lambda raw, bit: -(raw & ((1 << bit) - 1)) if raw & (1 << bit) else raw  # noqa: E731
    w = lambda i: block[i] | block[i + 1] << 8  # noqa: E731
    return (sm(w(0), 15), sm(w(2), 15), sm(w(4), 10), block[6], block[7])


class Tamper:
    """A wire as a fake servo sees it, with the packets of that servo changed on their way."""

    def __init__(self, wire, fn):
        self._wire, self._fn = wire, fn

    def transmit(self, sender, data, at=None):
        return self._wire.transmit(sender, self._fn(bytes(data)), at=at)

    def __getattr__(self, name):
        return getattr(self._wire, name)


def tamper(world, sid, fn):
    s = world.servos[sid]
    s.wire = Tamper(world.wires[world.bus_of(sid)], fn)


def untamper(world, sid):
    s = world.servos[sid]
    s.wire = world.wires[world.bus_of(sid)]


# --- the packets are those of the maker's library -------------------------------------------------------
def library_packet(world, bus_name, call):
    """The first packet that the maker's library puts on the wire during call()."""
    port = world.ports[bus_name]
    port.is_using = False  # a sync read leaves the library's port taken until it has read the answers
    ser = port.ser
    sent, original = [], ser.write
    ser.write = lambda data: (sent.append(bytes(data)), original(data))[1]
    try:
        call()
    finally:
        ser.write = original
        port.is_using = False
    return sent[0]


def our_packet(fn):
    bus = bl.Bus(BAUD, DELAY_US, MARGIN_US, RECOVER_US)
    assert fn(bus, 1000) == bl.BUS_OK
    out = bus.tx_take(1000)
    assert bus.tx_take(1000) == b""  # all of it came out
    return out


def test_ping_read_write_packets_equal_the_library(world):
    lib = world.ph["A"]
    for sid in (11, 42, 83):
        theirs = library_packet(world, "A", lambda: lib.ping(sid))
        assert our_packet(lambda b, t: b.ping(t, sid)) == theirs
    for sid, addr, n in ((11, 56, 8), (12, 56, 2), (13, 3, 2), (41, 40, 1)):
        theirs = library_packet(world, "A", lambda: lib.readTxRx(sid, addr, n))
        assert our_packet(lambda b, t: b.read(t, sid, addr, n)) == theirs
    for sid, addr, data in ((11, 41, [10, 0xDC, 5, 0, 0, 0xE8, 3]), (12, sdk.SMS_STS_TORQUE_ENABLE, [1]),
                            (13, sdk.SMS_STS_GOAL_POSITION_L, [0, 8])):
        theirs = library_packet(world, "A", lambda: lib.writeTxRx(sid, addr, len(data), data))
        assert our_packet(lambda b, t: b.write(t, sid, addr, bytes(data))) == theirs
    theirs = library_packet(world, "A", lambda: lib.write1ByteTxRx(sdk.BROADCAST_ID, sdk.SMS_STS_LOCK, 0))
    assert our_packet(lambda b, t: b.write(t, 0xFE, sdk.SMS_STS_LOCK, bytes([0]))) == theirs


def test_sync_write_packet_equals_the_library(world):
    lib = world.ph["A"]
    rng = random.Random(3)
    goals = [(rng.randrange(256), rng.randrange(-2000, 4096), 0, rng.randrange(0, 3000)) for _ in IDS_A]
    for sid, (acc, pos, _, speed) in zip(IDS_A, goals):
        assert lib.SyncWritePosEx(sid, pos, speed, acc)
    theirs = library_packet(world, "A", lib.groupSyncWrite.txPacket)
    lib.groupSyncWrite.clearParam()
    assert len(theirs) == 104
    assert our_packet(lambda b, t: b.write_goals(t, IDS_A, goals)) == theirs
    # the generic call, with the rows built by hand
    rows = []
    for acc, pos, tm, speed in goals:
        raw = (-pos | 1 << 15) if pos < 0 else pos
        rows.append(bytes([acc, raw & 255, raw >> 8, 0, 0, speed & 255, speed >> 8]))
    assert our_packet(lambda b, t: b.sync_write(t, sdk.SMS_STS_ACC, 7, IDS_A, rows)) == theirs


def test_sync_read_packet_equals_the_library(world):
    lib = world.ph["A"]
    for ids, addr, n in ((IDS_A, 56, 8), (IDS_A[:3], 56, 2), (IDS_A[5:6], 40, 24)):
        g = sdk.GroupSyncRead(lib, addr, n)
        for sid in ids:
            g.addParam(sid)
        theirs = library_packet(world, "A", g.txPacket)
        assert our_packet(lambda b, t: b.sync_read(t, addr, n, ids)) == theirs
    assert len(theirs) == 8 + 1
    g = sdk.GroupSyncRead(lib, 56, 8)
    for sid in IDS_A:
        g.addParam(sid)
    assert len(library_packet(world, "A", g.txPacket)) == 20
    assert our_packet(lambda b, t: b.read_states(t, IDS_A)) == library_packet(world, "A", g.txPacket)


# --- 24 fake servos on two wires --------------------------------------------------------------------------
def test_goals_of_12_in_one_packet_and_state_of_12_in_one_request(world):
    for name, ids in BUSES.items():
        pump = Pump(world, name)
        for k, sid in enumerate(ids):  # stationary servos with a known state
            world.servos[sid].position = 1500.0 + 10 * k
        goals = goals_for(ids, k=len(name))
        res = do(world, pump, write_goals(ids, goals))
        assert res.state == bl.BUS_DONE and res.statuses == []
        assert len(pump.sent) == 1 and len(pump.sent[0]) == 104  # one packet for twelve servos
        for sid, (acc, pos, tm, speed) in zip(ids, goals):
            s = world.servos[sid]
            assert s.goal_position() == pos
            assert s.table[servo_mod.ACC] == acc
            assert s.table[servo_mod.GOAL_SPEED] | s.table[servo_mod.GOAL_SPEED + 1] << 8 == speed
        res = do(world, pump, read_states(ids))
        assert res.state == bl.BUS_DONE and res.statuses == [bl.BUS_OK] * 12 and res.error == bl.BUS_OK
        assert len(pump.sent) == 2 and len(pump.sent[1]) == 20  # one request, twelve answers
        for k, sid in enumerate(ids):
            assert res.data[k] == table_block(world.servos[sid])  # the bytes the fake servo holds
            st, state = res.states[k]
            assert st == bl.BUS_OK
            assert state.tuple() == decode(table_block(world.servos[sid]))
            assert state.tuple() == (1500 + 10 * k, 0, 0, 120, 25)  # position, speed, load, 12.0 V, 25 C
    # the packets of both exchanges, as the wire carried them: the host sent 104 + 20 bytes on each
    assert [w for w in world.wires["A"].log if w[1] == "host"].__len__() == 124


def test_a_servo_that_is_moving_is_read_as_it_moves(world):
    pump = Pump(world, "A")
    sid = IDS_A[0]
    world.servos[sid].set_external_torque(0.0)
    do(world, pump, lambda b, t: b.write(t, sid, servo_mod.TORQUE_ENABLE, bytes([1])))
    do(world, pump, write_goals([sid], [(20, 3000, 0, 1500)]))
    world.run_ms(50)
    res = do(world, pump, read_states([sid]))
    st, state = res.states[0]
    assert st == bl.BUS_OK and 2048 < state.position < 3000 and state.speed > 0


def test_ping_read_write_one_servo(world):
    pump = Pump(world, "B")
    res = do(world, pump, lambda b, t: b.ping(t, 21))
    assert res.state == bl.BUS_DONE and res.statuses == [bl.BUS_OK] and res.data == [b""]
    res = do(world, pump, lambda b, t: b.read(t, 21, 3, 2))
    assert res.data == [bytes([servo_mod.MODEL_NUMBER_VALUE & 255, servo_mod.MODEL_NUMBER_VALUE >> 8])]
    res = do(world, pump, lambda b, t: b.write(t, 21, servo_mod.ACC, bytes([9, 0x00, 0x08, 0, 0, 0xE8, 3])))
    assert res.state == bl.BUS_DONE and world.servos[21].goal_position() == 2048
    # a write for everybody is not answered
    res = do(world, pump, lambda b, t: b.write(t, 0xFE, servo_mod.LOCK, bytes([0])))
    assert res.state == bl.BUS_DONE and pump.finished[-1].time - pump.started_at == 8 * BYTE_US
    assert all(world.servos[i].table[servo_mod.LOCK] == 0 for i in IDS_B)


def test_the_echo_option_against_a_wire_that_hears_its_own_bytes(world):
    world.wires["A"].host.hear_own = True
    pump = Pump(world, "A", echo=1)
    res = do(world, pump, read_states(IDS_A))
    assert res.statuses == [bl.BUS_OK] * 12
    res = do(world, pump, lambda b, t: b.ping(t, 11))
    assert res.statuses == [bl.BUS_OK]
    # with the wrong option, our own request would be taken for the start of an answer
    world.wires["A"].host.hear_own = False
    pump = Pump(world, "A", echo=1)  # skips the first 20 bytes of the answers
    res = do(world, pump, read_states(IDS_A))
    assert res.statuses[0] != bl.BUS_OK or res.statuses[-1] != bl.BUS_OK


# --- faults ------------------------------------------------------------------------------------------------
def test_silent_servo_damaged_answer_and_short_answer(world):
    pump = Pump(world, "A")
    ids = IDS_A
    silent, damaged, short = 13, 42, 83  # indexes 2, 4 and 11 (the last: nothing follows its cut answer)
    world.faults.silence(silent)
    tamper(world, damaged, lambda p: p[:-1] + bytes([p[-1] ^ 0x5A]))
    tamper(world, short, lambda p: p[:9])
    res = do(world, pump, read_states(ids))
    assert res.state == bl.BUS_FAILED
    want = [bl.BUS_OK] * 12
    want[ids.index(silent)] = bl.BUS_ERR_TIMEOUT
    want[ids.index(damaged)] = bl.BUS_ERR_BAD_CHECKSUM
    want[ids.index(short)] = bl.BUS_ERR_SHORT
    assert res.statuses == want
    assert res.error == bl.BUS_ERR_TIMEOUT  # the first that is not OK
    assert res.time <= pump.deadline  # within the timeout
    for k, sid in enumerate(ids):  # the other nine are read
        if want[k] == bl.BUS_OK:
            assert res.data[k] == table_block(world.servos[sid])
        else:
            assert res.data[k] == b""
    # the next cycle is clean
    world.faults.unsilence(silent)
    untamper(world, damaged)
    untamper(world, short)
    res = do(world, pump, read_states(ids))
    assert res.state == bl.BUS_DONE and res.statuses == [bl.BUS_OK] * 12
    for k, sid in enumerate(ids):
        assert res.data[k] == table_block(world.servos[sid])


def test_a_damaged_answer_in_the_middle_does_not_hide_the_next(world):
    pump = Pump(world, "A")
    tamper(world, 12, lambda p: p[:9])  # cut: the answer of the next servo follows at once
    res = do(world, pump, read_states(IDS_A))
    assert res.statuses[1] in (bl.BUS_ERR_SHORT, bl.BUS_ERR_BAD_CHECKSUM)
    assert res.statuses[:1] + res.statuses[2:] == [bl.BUS_OK] * 11


def test_error_byte_of_the_servo_is_returned_with_its_bits(world):
    pump = Pump(world, "A")
    world.faults.temperature(12, 90.0)  # past its limit: the servo trips on overheat
    world.run_ms(5)
    res = do(world, pump, read_states(IDS_A))
    k = IDS_A.index(12)
    assert res.statuses[k] == bl.BUS_ERR_SERVO
    assert res.servo_errors[k] & servo_mod.ERR_OVERHEAT
    assert res.data[k] != b"" and res.states[k][0] == bl.BUS_ERR_SERVO and res.states[k][1].temperature == 90
    assert res.state == bl.BUS_FAILED and res.error == bl.BUS_ERR_SERVO
    assert [s for i, s in enumerate(res.statuses) if i != k] == [bl.BUS_OK] * 11


def test_one_silent_servo_alone_gives_timeout_at_the_deadline(world):
    pump = Pump(world, "B")
    world.faults.silence(33)
    res = do(world, pump, lambda b, t: b.ping(t, 33))
    assert res.state == bl.BUS_FAILED and res.statuses == [bl.BUS_ERR_TIMEOUT]
    # the request (6 bytes) + the delay + the answer (6 bytes) + the margin
    assert res.time - pump.started_at == 12 * BYTE_US + DELAY_US + MARGIN_US
    world.faults.unsilence(33)
    assert do(world, pump, lambda b, t: b.ping(t, 33)).statuses == [bl.BUS_OK]
    # a number on no servo: the same
    res = do(world, pump, lambda b, t: b.read(t, 99, 56, 8))
    assert res.statuses == [bl.BUS_ERR_TIMEOUT]
    assert do(world, pump, lambda b, t: b.ping(t, 33)).statuses == [bl.BUS_OK]


def test_leg_without_power_three_servos_silent(world):
    pump = Pump(world, "A")
    world.faults.leg_power(LEG_4, False)
    res = do(world, pump, read_states(IDS_A))
    want = [bl.BUS_ERR_TIMEOUT if sid in LEG_4 else bl.BUS_OK for sid in IDS_A]
    assert res.statuses == want and res.state == bl.BUS_FAILED
    assert res.time <= pump.deadline
    for k, sid in enumerate(IDS_A):
        assert (res.data[k] == b"") == (sid in LEG_4)
    # the goals still go out in one packet, and the powered servos take them
    res = do(world, pump, write_goals(IDS_A, goals_for(IDS_A)))
    assert res.state == bl.BUS_DONE
    assert world.servos[11].goal_position() == 1000
    world.faults.leg_power(LEG_4, True)
    res = do(world, pump, read_states(IDS_A))
    assert res.statuses == [bl.BUS_OK] * 12


def noisy_run(seed, cycles=120, rate=0.004):
    world = World()
    world.faults.noise("A", rate, random.Random(seed))
    world.faults.noise("B", rate, random.Random(seed + 1))
    pumps = [Pump(world, "A"), Pump(world, "B")]
    ids = {"A": IDS_A, "B": IDS_B}
    plans = {p: [] for p in pumps}
    for _ in range(cycles):
        for p in pumps:
            plans[p].append(write_goals(ids[p.name], goals_for(ids[p.name])))
            plans[p].append(read_states(ids[p.name]))
    run(world, pumps, plans)
    return world, pumps


def test_noisy_line_gives_errors_and_never_wrong_data():
    world, pumps = noisy_run(5)
    seen = set()
    for p in pumps:
        ids = IDS_A if p.name == "A" else IDS_B
        for res in p.finished[1::2]:  # the reads
            seen.update(res.statuses)
            for k, sid in enumerate(ids):
                if res.statuses[k] == bl.BUS_OK:  # a good checksum: the bytes are those of the servo
                    assert res.data[k] == table_block(world.servos[sid])
    assert bl.BUS_OK in seen and seen - {bl.BUS_OK}
    assert seen <= {bl.BUS_OK, bl.BUS_ERR_TIMEOUT, bl.BUS_ERR_BAD_CHECKSUM, bl.BUS_ERR_SHORT,
                    bl.BUS_ERR_WRONG_ID, bl.BUS_ERR_FRAMING}
    assert sum(w.damaged_bytes for w in world.wires.values()) > 0
    # the line becomes quiet: the next cycle is clean
    world.faults.noise("A", 0.0)
    world.faults.noise("B", 0.0)
    pump = pumps[0]
    res = do(world, pump, read_states(IDS_A))
    assert res.statuses == [bl.BUS_OK] * 12


def test_noisy_line_on_the_answers_of_one_servo_only(world):
    pump = Pump(world, "A")
    world.faults.noise("A", 1.0, random.Random(1), senders=[world.servos[41]])
    res = do(world, pump, read_states(IDS_A))
    k = IDS_A.index(41)
    assert res.statuses[k] != bl.BUS_OK
    assert [s for i, s in enumerate(res.statuses) if i != k] == [bl.BUS_OK] * 11
    world.faults.noise("A", 0.0)
    assert do(world, pump, read_states(IDS_A)).statuses == [bl.BUS_OK] * 12


# --- two buses at once, without threads ---------------------------------------------------------------------
def one_cycle(world, silent=()):
    for sid in silent:
        world.faults.silence(sid)
    pumps = [Pump(world, "A"), Pump(world, "B")]
    ids = {"A": IDS_A, "B": IDS_B}
    plans = {p: [write_goals(ids[p.name], goals_for(ids[p.name])), read_states(ids[p.name])] for p in pumps}
    t0 = world.clock.now
    run(world, pumps, plans)
    return pumps, max(p.finished[-1].time for p in pumps) - t0


def test_two_buses_in_one_loop_cycle_time():
    world = World()
    pumps, cycle = one_cycle(world)
    print("\ncycle of two buses (sync write then sync read of 12 servos on each): %.3f ms" % (cycle / 1000))
    assert cycle < 10000  # of the 20 ms of the control loop
    one_bus = (104 + 20 + 12 * 14) * BYTE_US + 12 * DELAY_US  # what one bus takes alone
    assert cycle == one_bus  # the two buses overlap in time: the cycle is not twice that
    for p in pumps:
        assert p.finished[-1].state == bl.BUS_DONE and p.finished[-1].statuses == [bl.BUS_OK] * 12
        assert [len(s) for s in p.sent] == [104, 20]
    # the buses really ran at the same time: both wires were busy over the same interval
    a, b = (w.log for w in (world.wires["A"], world.wires["B"]))
    assert a[0][0] == b[0][0] and a[-1][0] == b[-1][0]


def test_two_buses_worst_case_one_silent_servo_on_each():
    world = World()
    pumps, cycle = one_cycle(world, silent=(83, 73))  # the last of each list: the longest wait
    print("\ncycle of two buses with one silent servo on each: %.3f ms" % (cycle / 1000))
    assert cycle < 10000
    one_bus = (104 + 20 + 12 * 14) * BYTE_US + 12 * DELAY_US + MARGIN_US
    assert cycle == one_bus
    for p, silent in zip(pumps, (83, 73)):
        res = p.finished[-1]
        ids = IDS_A if p.name == "A" else IDS_B
        assert res.statuses == [bl.BUS_ERR_TIMEOUT if sid == silent else bl.BUS_OK for sid in ids]
        assert res.time <= p.deadline


def test_two_buses_cycles_follow_one_another_without_drift():
    world = World()
    pumps = [Pump(world, "A"), Pump(world, "B")]
    ids = {"A": IDS_A, "B": IDS_B}
    ends = []
    for cycle in range(5):  # the control loop: one cycle every 20 ms
        start = cycle * 20000
        world.clock.run_until(start)
        plans = {p: [write_goals(ids[p.name], goals_for(ids[p.name], cycle)), read_states(ids[p.name])] for p in pumps}
        run(world, pumps, plans)
        ends.append(world.clock.now - start)
        assert all(p.finished[-1].statuses == [bl.BUS_OK] * 12 for p in pumps)
    assert len(set(ends)) == 1 and ends[0] < 10000


# --- the same run twice -------------------------------------------------------------------------------------
def test_the_same_run_twice_gives_the_same_bytes():
    runs = []
    for _ in range(2):
        world, pumps = noisy_run(9, cycles=40, rate=0.01)
        runs.append((
            [w.wire_bytes() for w in world.wires.values()],
            [[(r.time, r.state, r.statuses, r.data) for r in p.finished] for p in pumps],
            [p.sent for p in pumps],
        ))
    assert runs[0] == runs[1]
    assert len(runs[0][0][0]) > 5000
    world, pumps = noisy_run(10, cycles=40, rate=0.01)  # another seed: other bytes
    assert [w.wire_bytes() for w in world.wires.values()] != runs[0][0]
