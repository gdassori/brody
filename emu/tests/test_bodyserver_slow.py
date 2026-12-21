"""A client that does not read is closed alone, and the body goes on for the others (F18); the server empties what the scenarios
keep (the events of the ground too). The rule that decides is in the C layer (body/src/session.c); here it is seen on sockets."""
import asyncio
import json
import pathlib
import sys
import time

import pytest
from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import bodyserver  # noqa: E402

HELLO = {"t": "hello", "v": 1, "token": "emu"}


def hello(ws, **extra):
    ws.send(json.dumps({**HELLO, **extra}))
    m = json.loads(ws.recv(timeout=15))
    assert m["t"] == "hello"
    return m


def keep_reading(ws, pred, keep_alive=None, limit=5000):
    """Read until `pred(message)`; a commander sends a hello every ten messages so that the body keeps its session (5 s of
    the body's time, which at this speed is a fraction of a second: nothing here counts wall time)."""
    for i in range(limit):
        if keep_alive is not None and i % 10 == 9:
            keep_alive.send(json.dumps(HELLO))
        m = json.loads(ws.recv(timeout=15))
        if pred(m):
            return m
    raise AssertionError("the message never came")


def test_a_client_that_never_reads_is_closed_alone_and_the_others_go_on():
    with bodyserver.ThreadedServer(speed=20.0, floor=False) as server:
        b = connect(server.url, open_timeout=10, legacy=True)       # the commander
        a = connect(server.url, open_timeout=10, legacy=True)       # reads, but never does
        w = connect(server.url, open_timeout=10, legacy=True)       # reads
        assert hello(b)["role"] == "command"
        assert hello(a, role="watch")["role"] == "watch"
        assert hello(w, role="watch")["role"] == "watch"

        def stuff():
            """Its queue is full and nothing empties it: the same as a socket that the peer does not read."""
            victim = server.server.clients[1]       # the places are given in the order of the connections: b 0, a 1, w 2
            victim.queue = asyncio.Queue(1)
            victim.queue.put_nowait("x")
        server.call(stuff)
        b.send(json.dumps({"t": "stand", "v": 1}))
        keep_reading(b, lambda m: m["t"] == "state" and m["state"] == "standing", keep_alive=b)
        with pytest.raises(ConnectionClosed) as e:   # the state it could not be given closed it, and it alone
            keep_reading(a, lambda m: False, limit=2000)
        assert e.value.rcvd.code == 1013
        survivor = w
        # the body went on: the commander and the one that reads still get telemetry, later and later
        times = []
        for _ in range(5):
            m = keep_reading(b, lambda m: m["t"] == "telemetry", keep_alive=b)
            times.append(m["time_us"])
        assert times == sorted(times) and times[-1] > times[0]
        m = keep_reading(survivor, lambda m: m["t"] == "telemetry" and m["time_us"] >= times[-1])
        assert m["state"] == "standing"
        assert server.call(lambda: server.server._pump_task.done()) is False
        assert server.call(lambda: len(server.server.clients)) == 2
        for ws in (a, b, w):
            ws.close()


def test_the_server_empties_what_the_scenarios_keep():
    s = bodyserver.BodyServer(speed=1.0, floor=True)
    s._wall0 = time.monotonic()
    w = s.world
    w.send("hello", version=1)
    w.send("stand")
    w.run_until(w.clock.now + 12_000_000)     # the body stands up on the floor: the ground has things to say
    sim = s.sim
    sim.ground_events.append((0, "hit", 0, 0.0, "a foot hit the ground"))   # (the flat floor has none: one is put there)
    assert sim.ticks and sim.frames and sim.ground_events, "nothing was kept: the test would prove nothing"
    s._advance()
    assert not sim.ticks and not sim.frames and not sim.floor_events and not sim.ground_events
