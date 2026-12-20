"""Fake servos on fake buses, judged by the maker's Python library, unchanged (task 2.10)."""
import math
import pathlib
import random
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import bus as bus_mod  # noqa: E402
import faults as faults_mod  # noqa: E402
import ftport  # noqa: E402
import model as model_mod  # noqa: E402
import servo as servo_mod  # noqa: E402
from clock import Clock  # noqa: E402
import scservo_sdk as sdk  # noqa: E402  (the maker's library, put on the path by ftport)

MODEL = model_mod.load()
S = MODEL["servo"]
BUSES = MODEL["derived"]["buses"]
BYTE_US = MODEL["bus"]["bits_per_byte"] * 1000000 // MODEL["bus"]["baud"]
DELAY_US = round(S["answer_delay_ms"] * 1000)


class World:
    def __init__(self, seed=1, noise_seed=7):
        self.clock = Clock()
        self.rng = random.Random(noise_seed)
        self.wires = {n: bus_mod.Wire(self.clock, MODEL["bus"], n) for n in MODEL["bus"]["names"]}
        self.servos = servo_mod.build_servos(self.clock, self.wires, MODEL)
        servo_mod.start_stepping(self.clock, self.servos)
        self.faults = faults_mod.Faults(self.clock, self.servos, self.wires)
        self.ports = {n: ftport.VirtualPortHandler(self.clock, w) for n, w in self.wires.items()}
        for p in self.ports.values():
            assert p.openPort()
        self.ph = {n: sdk.sms_sts(p) for n, p in self.ports.items()}

    def bus_of(self, sid):
        return next(n for n, ids in BUSES.items() if sid in ids)

    def lib(self, sid):
        return self.ph[self.bus_of(sid)]

    def run_ms(self, ms):
        self.clock.advance(round(ms * 1000))


@pytest.fixture
def world():
    return World()


def test_registers_are_the_ones_of_the_library():
    for ours, theirs in [("ID", "SMS_STS_ID"), ("BAUD_RATE", "SMS_STS_BAUD_RATE"),
                         ("MIN_ANGLE_LIMIT", "SMS_STS_MIN_ANGLE_LIMIT_L"), ("MAX_ANGLE_LIMIT", "SMS_STS_MAX_ANGLE_LIMIT_L"),
                         ("MODE", "SMS_STS_MODE"), ("TORQUE_ENABLE", "SMS_STS_TORQUE_ENABLE"), ("ACC", "SMS_STS_ACC"),
                         ("GOAL_POSITION", "SMS_STS_GOAL_POSITION_L"), ("GOAL_TIME", "SMS_STS_GOAL_TIME_L"),
                         ("GOAL_SPEED", "SMS_STS_GOAL_SPEED_L"), ("LOCK", "SMS_STS_LOCK"),
                         ("PRESENT_POSITION", "SMS_STS_PRESENT_POSITION_L"), ("PRESENT_SPEED", "SMS_STS_PRESENT_SPEED_L"),
                         ("PRESENT_LOAD", "SMS_STS_PRESENT_LOAD_L"), ("PRESENT_VOLTAGE", "SMS_STS_PRESENT_VOLTAGE"),
                         ("PRESENT_TEMPERATURE", "SMS_STS_PRESENT_TEMPERATURE"), ("MOVING", "SMS_STS_MOVING"),
                         ("PRESENT_CURRENT", "SMS_STS_PRESENT_CURRENT_L"), ("MODEL_NUMBER", "SMS_STS_MODEL_L")]:
        assert getattr(servo_mod, ours) == getattr(sdk, theirs), ours
    assert (servo_mod.INST_SYNC_READ, servo_mod.INST_SYNC_WRITE, servo_mod.BROADCAST_ID) == (
        sdk.INST_SYNC_READ, sdk.INST_SYNC_WRITE, sdk.BROADCAST_ID)
    assert (servo_mod.ERR_VOLTAGE, servo_mod.ERR_OVERHEAT, servo_mod.ERR_CURRENT, servo_mod.ERR_OVERLOAD) == (
        sdk.ERRBIT_VOLTAGE, sdk.ERRBIT_OVERHEAT, sdk.ERRBIT_OVERELE, sdk.ERRBIT_OVERLOAD)


def test_ping_read_write_24_servos_one_by_one(world):
    assert len(world.servos) == 24
    for sid in MODEL["derived"]["servo_numbers"]:
        lib = world.lib(sid)
        model_number, result, err = lib.ping(sid)
        assert (result, err, model_number) == (sdk.COMM_SUCCESS, 0, servo_mod.MODEL_NUMBER_VALUE), sid
        pos, result, err = lib.ReadPos(sid)
        assert (result, err, pos) == (sdk.COMM_SUCCESS, 0, 2048)
        goal = 1500 + sid
        assert lib.WritePosEx(sid, goal, 1000, 10) == (sdk.COMM_SUCCESS, 0)
        data, result, err = lib.readTxRx(sid, sdk.SMS_STS_ACC, 7)  # what was written, as it was written
        assert (result, err) == (sdk.COMM_SUCCESS, 0)
        assert data == [10, goal & 0xFF, goal >> 8, 0, 0, 1000 & 0xFF, 1000 >> 8]
        assert world.servos[sid].goal_position() == goal


def test_sync_write_and_sync_read_12_servos_on_each_wire(world):
    for bus, ids in BUSES.items():
        lib = world.ph[bus]
        for sid in ids:
            assert lib.SyncWritePosEx(sid, 1000 + 7 * sid, 800, 5)
        assert lib.groupSyncWrite.txPacket() == sdk.COMM_SUCCESS
        lib.groupSyncWrite.clearParam()
        world.run_ms(2)
        for sid in ids:  # one by one: what the sync write put in the table
            data, result, err = lib.readTxRx(sid, sdk.SMS_STS_ACC, 7)
            goal = 1000 + 7 * sid
            assert (result, err) == (sdk.COMM_SUCCESS, 0)
            assert data == [5, goal & 0xFF, goal >> 8, 0, 0, 800 & 0xFF, 800 >> 8], sid
        # many at once: position, speed, load, voltage, temperature (addresses 56 to 63)
        g = sdk.GroupSyncRead(lib, sdk.SMS_STS_PRESENT_POSITION_L, 8)
        for sid in ids:
            assert g.addParam(sid)
        assert g.txRxPacket() == sdk.COMM_SUCCESS
        for sid in ids:
            ok, err = g.isAvailable(sid, sdk.SMS_STS_PRESENT_VOLTAGE, 1)
            assert ok and err == 0
            assert g.getData(sid, sdk.SMS_STS_PRESENT_VOLTAGE, 1) == 120
            assert g.getData(sid, sdk.SMS_STS_PRESENT_TEMPERATURE, 1) == 25
            assert g.getData(sid, sdk.SMS_STS_PRESENT_LOAD_L, 2) == 0
            assert abs(g.getData(sid, sdk.SMS_STS_PRESENT_POSITION_L, 2) - 2048) < 100


def test_wrong_checksum_other_number_and_broadcast(world):
    wire, host = world.wires["A"], world.wires["A"].host
    pkt = bytearray([0xFF, 0xFF, 11, 2, sdk.INST_PING, 0])
    pkt[5] = servo_mod.checksum(pkt[2:5])
    host.write(pkt)
    world.run_ms(1)
    assert host.read() == servo_mod.status_packet(11, 0)
    bad = bytearray(pkt)
    bad[5] ^= 1
    host.write(bad)
    world.run_ms(1)
    assert host.read() == b""  # a wrong checksum is ignored
    other = bytearray(pkt)
    other[2] = 99
    other[5] = servo_mod.checksum(other[2:5])
    host.write(other)
    world.run_ms(1)
    assert host.read() == b""  # a number that is on no servo
    # the broadcast number: a write reaches every servo of the wire and nobody answers
    lib = world.ph["A"]
    assert lib.write1ByteTxRx(sdk.BROADCAST_ID, sdk.SMS_STS_LOCK, 0) == (sdk.COMM_SUCCESS, 0)
    world.run_ms(1)
    assert all(world.servos[i].table[servo_mod.LOCK] == 0 for i in BUSES["A"])
    assert all(world.servos[i].table[servo_mod.LOCK] == 1 for i in BUSES["B"])
    assert world.wires["A"].host.read() == b""


def test_eprom_lock_and_id_change(world):
    lib = world.ph["A"]
    assert lib.write1ByteTxRx(11, sdk.SMS_STS_ID, 111) == (sdk.COMM_SUCCESS, 0)
    assert world.servos[11].id == 11  # the lock is on: ignored
    assert lib.unLockEprom(11) == (sdk.COMM_SUCCESS, 0)
    assert lib.write1ByteTxRx(11, sdk.SMS_STS_ID, 111) == (sdk.COMM_SUCCESS, 0)
    assert lib.ping(111)[1] == sdk.COMM_SUCCESS
    assert lib.ping(11)[1] == sdk.COMM_RX_TIMEOUT


def expected_move_ms(distance, vmax, acc):
    a = acc * servo_mod.ACC_UNIT_STEPS_S2
    if distance >= vmax * vmax / a:
        return (distance / vmax + vmax / a) * 1000
    return 2 * math.sqrt(distance / a) * 1000


@pytest.mark.parametrize("distance,speed,acc", [(1000, 1500, 20), (200, 3000, 10), (1500, 0, 50)])
def test_goal_is_reached_in_the_time_of_the_limits(world, distance, speed, acc):
    sv = world.servos[11]
    lib = world.ph["A"]
    assert lib.write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1) == (sdk.COMM_SUCCESS, 0)
    t0 = world.clock.now
    assert lib.WritePosEx(11, 2048 + distance, speed, acc) == (sdk.COMM_SUCCESS, 0)
    t_cmd = world.clock.now
    vmax = min(speed, sv.max_speed) if speed else sv.max_speed
    assert sv.max_speed == pytest.approx(4096 / 6 / S["no_load_speed_s_per_60deg"])
    expected = expected_move_ms(distance, vmax, acc)
    reached = None
    while world.clock.now - t_cmd < 3 * expected * 1000 and reached is None:
        world.clock.advance(1000)
        if sv.position >= 2048 + distance - 0.5:
            reached = (world.clock.now - t_cmd) / 1000
    assert reached is not None
    assert reached == pytest.approx(expected, rel=0.05), (reached, expected)
    world.run_ms(50)
    assert lib.ReadMoving(11)[0] == 0
    assert t0 <= t_cmd


def test_limits_of_angle_and_torque_off(world):
    sv = world.servos[12]
    lib = world.ph["A"]
    lib.unLockEprom(12)
    assert lib.write2ByteTxRx(12, sdk.SMS_STS_MIN_ANGLE_LIMIT_L, 1900) == (sdk.COMM_SUCCESS, 0)
    assert lib.write2ByteTxRx(12, sdk.SMS_STS_MAX_ANGLE_LIMIT_L, 2200) == (sdk.COMM_SUCCESS, 0)
    lib.write1ByteTxRx(12, sdk.SMS_STS_TORQUE_ENABLE, 1)
    lib.WritePosEx(12, 4000, 3000, 0)
    world.run_ms(500)
    assert sv.position == 2200
    lib.WritePosEx(12, -100, 3000, 0)  # the library writes a negative position with the sign bit
    world.run_ms(500)
    assert sv.position == 1900
    lib.write1ByteTxRx(12, sdk.SMS_STS_TORQUE_ENABLE, 0)
    lib.WritePosEx(12, 2100, 3000, 0)
    world.run_ms(500)
    assert sv.position == 1900  # torque off: it stays where it is
    sv.set_external_torque(3.0)  # unless the outside moves it
    world.run_ms(100)
    assert sv.position > 1900


def test_a_read_of_12_servos_takes_the_time_of_the_design(world):
    lib, wire = world.ph["A"], world.wires["A"]
    g = sdk.GroupSyncRead(lib, sdk.SMS_STS_PRESENT_POSITION_L, 8)
    for sid in BUSES["A"]:
        g.addParam(sid)
    wire.exchange_begin()
    t0 = world.clock.now
    assert g.txRxPacket() == sdk.COMM_SUCCESS
    elapsed = world.clock.now - t0
    request, answer = 8 + 12, 6 + 8  # 20 bytes and 14 bytes, as the design says
    assert wire.exchange_end() == elapsed
    assert elapsed == (request + 12 * answer) * BYTE_US + 12 * DELAY_US
    print("read of 12 on the virtual clock: %.3f ms (design 5.48)" % (elapsed / 1000))
    assert elapsed / 1000 == pytest.approx(5.48, rel=0.10)


def test_write_of_12_goals_then_read_takes_the_time_of_the_design(world):
    lib, wire = world.ph["A"], world.wires["A"]
    g = sdk.GroupSyncRead(lib, sdk.SMS_STS_PRESENT_POSITION_L, 8)
    for sid in BUSES["A"]:
        g.addParam(sid)
        lib.SyncWritePosEx(sid, 2048 + sid, 1000, 10)
    wire.exchange_begin()
    t0 = world.clock.now
    assert lib.groupSyncWrite.txPacket() == sdk.COMM_SUCCESS
    assert g.txRxPacket() == sdk.COMM_SUCCESS
    elapsed = world.clock.now - t0
    # The library's sync write carries 7 bytes for each servo (acceleration, position, time, speed):
    # 104 bytes. The design counted 6 bytes: 92 bytes.
    write_len = 8 + 12 * (1 + 7)
    assert write_len == 104
    assert elapsed == (write_len + 20 + 12 * 14) * BYTE_US + 12 * DELAY_US
    assert wire.exchange_end() == elapsed
    print("write of 12 then read of 12 on the virtual clock: %.3f ms (design 6.38)" % (elapsed / 1000))
    assert elapsed / 1000 == pytest.approx(6.38, rel=0.10)
    assert world.servos[11].goal_position() == 2059


def test_two_wires_overlap_in_time(world):
    ga = sdk.GroupSyncRead(world.ph["A"], 56, 8)
    gb = sdk.GroupSyncRead(world.ph["B"], 56, 8)
    for sid in BUSES["A"]:
        ga.addParam(sid)
    for sid in BUSES["B"]:
        gb.addParam(sid)
    assert ga.txPacket() == sdk.COMM_SUCCESS and gb.txPacket() == sdk.COMM_SUCCESS
    assert ga.rxPacket() == sdk.COMM_SUCCESS and gb.rxPacket() == sdk.COMM_SUCCESS
    assert world.clock.now == 5480  # both exchanges ran in the same 5.48 ms


# --- faults ------------------------------------------------------------------------------------
def test_silent_servo(world):
    lib = world.ph["A"]
    world.faults.silence(22 if False else 12)
    assert lib.ping(12)[1] == sdk.COMM_RX_TIMEOUT
    assert world.servos[12].silent
    g = sdk.GroupSyncRead(lib, 56, 8)
    for sid in BUSES["A"]:
        g.addParam(sid)
    assert g.txRxPacket() != sdk.COMM_SUCCESS or not g.last_result  # the answer of one is missing
    assert g.isAvailable(12, 63, 1)[0] is False and g.isAvailable(11, 63, 1)[0] is True
    world.faults.unsilence(12)
    assert lib.ping(12)[1] == sdk.COMM_SUCCESS
    assert g.txRxPacket() == sdk.COMM_SUCCESS and g.last_result


def test_silent_by_time(world):
    world.faults.silence(11, at=50000)
    assert world.ph["A"].ping(11)[1] == sdk.COMM_SUCCESS
    world.run_ms(60)
    assert world.ph["A"].ping(11)[1] == sdk.COMM_RX_TIMEOUT
    assert world.faults.events[0][0] == 50000


def test_leg_without_power(world):
    leg = [41, 42, 43]  # leg 4, on bus A
    lib = world.ph["A"]
    for sid in leg:
        lib.write1ByteTxRx(sid, sdk.SMS_STS_TORQUE_ENABLE, 1)
    world.faults.leg_power(leg, False)
    for sid in leg:
        assert lib.ping(sid)[1] == sdk.COMM_RX_TIMEOUT
        assert world.servos[sid].table[servo_mod.TORQUE_ENABLE] == 0  # limp
    assert lib.ping(11)[1] == sdk.COMM_SUCCESS  # the others on the wire are not touched
    world.faults.leg_power(leg, True)
    for sid in leg:
        assert lib.ping(sid) == (servo_mod.MODEL_NUMBER_VALUE, sdk.COMM_SUCCESS, 0)
        assert lib.read1ByteTxRx(sid, sdk.SMS_STS_TORQUE_ENABLE)[0] == 0  # it comes back limp


def test_noisy_line_damages_answers_and_ends_clean(world):
    lib, wire = world.ph["A"], world.wires["A"]
    world.faults.noise("A", 1.0, world.rng, senders=[world.servos[11]])
    model_number, result, err = lib.ping(11)
    assert result == sdk.COMM_RX_CORRUPT  # bytes arrived, but they are not an answer
    assert wire.damaged_bytes >= 6
    world.faults.noise("A", 0.0)
    assert lib.ping(11) == (servo_mod.MODEL_NUMBER_VALUE, sdk.COMM_SUCCESS, 0)
    # a line damaged at a given rate: some packets get through, some do not
    world.faults.noise("A", 0.03, world.rng)
    results = [lib.ping(11)[1] for _ in range(150)]
    assert results.count(sdk.COMM_SUCCESS) not in (0, 150)
    assert set(results) <= {sdk.COMM_SUCCESS, sdk.COMM_RX_CORRUPT, sdk.COMM_RX_TIMEOUT}
    world.faults.noise("A", 0.0)
    assert [lib.ping(11)[1] for _ in range(5)] == [sdk.COMM_SUCCESS] * 5


def test_two_devices_speaking_at_once_damage_the_overlap(world):
    wire = world.wires["A"]
    wire.transmit(world.servos[11], b"\x01\x02\x03\x04", at=100)
    wire.transmit(world.servos[12], b"\x10\x20", at=120)  # overlaps the third and fourth bytes
    world.run_ms(1)
    heard = wire.host.read()
    assert heard[:2] == b"\x01\x02" and heard[2] != 3 and heard[3] != 4
    assert wire.damaged_bytes == 4 and wire.bytes == 6 and wire.packets == 2


def test_wire_counts_and_hear_own(world):
    wire = world.wires["B"]
    wire.host.write(b"\x00\x00\x00")
    world.run_ms(1)
    assert wire.host.read() == b"" and wire.bytes == 3 and wire.packets == 1 and wire.damaged_bytes == 0
    wire.host.hear_own = True
    wire.host.write(b"\x01\x02")
    world.run_ms(1)
    assert wire.host.read() == b"\x01\x02"


def test_low_supply_voltage(world):
    lib = world.ph["A"]
    lib.write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1)
    world.faults.supply_voltage(5.0)
    v, result, err = lib.read1ByteTxRx(11, sdk.SMS_STS_PRESENT_VOLTAGE)
    assert (v, result, err) == (50, sdk.COMM_SUCCESS, sdk.ERRBIT_VOLTAGE)
    assert world.servos[11].table[servo_mod.TORQUE_ENABLE] == 0
    world.faults.supply_voltage(12.0)
    v, result, err = lib.read1ByteTxRx(11, sdk.SMS_STS_PRESENT_VOLTAGE)
    assert (v, result, err) == (120, sdk.COMM_SUCCESS, 0)
    assert lib.ping(11)[2] == 0


def test_servo_at_its_temperature_limit(world):
    lib = world.ph["A"]
    lib.write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1)
    world.faults.temperature(11, S["temperature_limit"])
    world.run_ms(5)
    t, result, err = lib.read1ByteTxRx(11, sdk.SMS_STS_PRESENT_TEMPERATURE)
    assert (t, result, err) == (70, sdk.COMM_SUCCESS, sdk.ERRBIT_OVERHEAT)
    assert world.servos[11].table[servo_mod.TORQUE_ENABLE] == 0
    world.faults.temperature(11, S["ambient_temperature"])
    world.run_ms(5)
    assert lib.ping(11) == (servo_mod.MODEL_NUMBER_VALUE, sdk.COMM_SUCCESS, 0)
    assert lib.write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1) == (sdk.COMM_SUCCESS, 0)
    assert world.servos[11].torque_on


def test_heat_follows_the_current(world):
    sv = world.servos[11]
    world.ph["A"].write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1)
    sv.set_external_torque(15.0)
    world.run_ms(20000)
    assert sv.temperature > S["ambient_temperature"] + 5
    sv.set_external_torque(0.0)
    for _ in range(600):
        sv.step(1000000)  # ten minutes in steps of a second
    assert sv.temperature < S["ambient_temperature"] + 1


# --- load ----------------------------------------------------------------------------------------
def test_moderate_torque_shows_as_load_and_current(world):
    lib, sv = world.ph["A"], world.servos[11]
    lib.write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1)
    sv.set_external_torque(-6.0)  # a fifth of the stall torque, pushing towards smaller positions
    world.run_ms(10)
    load, result, err = lib.read2ByteTxRx(11, sdk.SMS_STS_PRESENT_LOAD_L)
    assert (result, err) == (sdk.COMM_SUCCESS, 0)
    assert load == 200 | (1 << 10)  # 20.0 % of the maximum, direction bit set
    cur, _, _ = lib.read2ByteTxRx(11, sdk.SMS_STS_PRESENT_CURRENT_L)
    amps = S["current_idle"] + 6.0 / (S["stall_torque_kgcm"] / S["current_stall"])
    assert cur * servo_mod.CURRENT_UNIT_A == pytest.approx(amps, abs=0.01)
    assert sv.position == 2048  # it holds
    sv.set_external_torque(6.0)
    world.run_ms(10)
    assert lib.read2ByteTxRx(11, sdk.SMS_STS_PRESENT_LOAD_L)[0] == 200


def test_torque_above_stall_yields_and_trips_after_its_time(world):
    lib, sv = world.ph["A"], world.servos[11]
    lib.write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1)
    sv.set_external_torque(S["stall_torque_kgcm"] * 1.2)
    t0 = world.clock.now
    world.run_ms(1000)
    assert sv.position > 2048 + 100  # the joint yields
    assert sv.torque_on and sv.status == 0
    while sv.torque_on and world.clock.now - t0 < 5e6:
        world.clock.advance(1000)
    tripped_after = (world.clock.now - t0) / 1e6
    assert tripped_after == pytest.approx(min(S["overload_time"], S["current_limit_time"]), abs=0.01)
    assert sv.status & (servo_mod.ERR_OVERLOAD | servo_mod.ERR_CURRENT) == servo_mod.ERR_OVERLOAD | servo_mod.ERR_CURRENT
    err = lib.ping(11)[2]
    assert err & sdk.ERRBIT_OVERLOAD and err & sdk.ERRBIT_OVERELE
    assert lib.read1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE)[0] == 0
    # a new position command clears it (hardware page)
    sv.set_external_torque(0.0)
    assert lib.WritePosEx(11, 2048, 1000, 10) == (sdk.COMM_SUCCESS, 0)
    assert sv.status == 0 and sv.torque_on


def test_overload_only_when_it_lasts(world):
    lib, sv = world.ph["A"], world.servos[11]
    lib.write1ByteTxRx(11, sdk.SMS_STS_TORQUE_ENABLE, 1)
    for _ in range(3):  # 1.5 s over the limit, then a rest: never 2 s in a row
        sv.set_external_torque(S["stall_torque_kgcm"] * 0.9)
        world.run_ms(1500)
        sv.set_external_torque(0)
        world.run_ms(100)
    assert sv.torque_on and sv.status == 0


# --- determinism -----------------------------------------------------------------------------------
def run_noisy(seed):
    w = World(noise_seed=seed)
    w.wires["A"].set_noise(0.05, w.rng)
    lib = w.ph["A"]
    g = sdk.GroupSyncRead(lib, 56, 8)
    for sid in BUSES["A"]:
        g.addParam(sid)
        lib.SyncWritePosEx(sid, 1500, 500, 5)
    lib.groupSyncWrite.txPacket()
    g.txRxPacket()
    for sid in BUSES["A"]:
        lib.ping(sid)
        lib.WritePosEx(sid, 1600, 500, 5)
    return w.wires["A"].wire_bytes(), w.wires["A"].damaged_bytes


def test_same_seed_same_bytes_on_the_wire():
    a, damaged = run_noisy(3)
    b, _ = run_noisy(3)
    c, _ = run_noisy(4)
    assert a == b and len(a) > 500 and damaged > 0
    assert a != c
