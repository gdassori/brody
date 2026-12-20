"""The body protocol (docs/campaign/body-protocol.md) as a client sees it, against the emulated body on a socket."""
import json
import socket
import time

import pytest
from websockets.sync.client import connect

import bodyserver
from brody import BodyClient, ProtocolError
from brody.cli import main as brodyctl


def raw(server):
    return connect(server.url, open_timeout=10, legacy=True)


def hello(ws, **extra):
    ws.send(json.dumps({"t": "hello", "v": 1, "token": "emu", **extra}))
    return json.loads(ws.recv(timeout=15))


def read_until(ws, pred, limit=3000):
    for _ in range(limit):
        m = json.loads(ws.recv(timeout=15))
        if pred(m):
            return m
    raise AssertionError("the message never came")


def wait_for(cond, seconds=30.0):
    """Poll a condition of the server (not a duration of the body: nothing here depends on how fast the machine is)."""
    end = time.monotonic() + seconds
    while not cond():
        assert time.monotonic() < end, "the condition never held"
        time.sleep(0.01)


def answer(ws):
    """The next `error` of the body (a state or a telemetry may come in between: they are not answers)."""
    return read_until(ws, lambda m: m["t"] == "error")


def test_no_velocity_for_half_a_second_stops_the_walk(walk_server):
    c = BodyClient(walk_server.url).connect()
    assert c.do_stand()
    c.twist(0.05, 0.0, 0.0)           # once, and never renewed
    began = ended = None
    for m in c.messages():            # (the keep-alive is a hello: it does not renew a velocity)
        if m["t"] == "state" and m["state"] == "walking" and began is None:
            began = m["time_us"]
        if m["t"] == "state" and m["state"] == "standing" and began is not None:
            ended = m["time_us"]
            break
    c.close()
    assert began is not None and ended is not None
    assert 0.45 <= (ended - began) / 1e6 <= 1.2, "walked %.3f s on one twist" % ((ended - began) / 1e6)


def test_a_renewed_velocity_goes_on_walking(walk_server):
    c = BodyClient(walk_server.url).connect()
    assert c.do_stand()
    c.twist(0.05, 0.0, 0.0)
    seen = c.run_for(3.0, twist=(0.05, 0.0, 0.0))
    states = [m["state"] for m in seen if m["t"] == "telemetry"]
    assert states and set(states[-20:]) == {"walking"}
    c.close()


def test_a_connection_lost_for_five_seconds_sits_the_body_down(server):
    a = BodyClient(server.url).connect()
    assert a.do_stand()
    b = BodyClient(server.url, role="watch").connect()
    assert b.role == "command" or b.role == "watch"
    last = server.call(lambda: server.server._last_rx_us)     # when the commander last spoke, in the time of the body
    a._ws.close()                                              # the cable is pulled: no goodbye
    lost = None
    for m in b.messages(keep_alive=False):
        if m["t"] == "event" and m["event"] == "link_lost":
            lost = m["time_us"]
        if m["t"] == "state" and m["state"] == "rest":
            break
    b.close()
    assert lost is not None
    silence = (lost - last) / 1e6
    assert 5.0 <= silence <= 5.3, "the body gave up after %.3f s of silence" % silence
    assert b.state == "rest"


def test_a_message_of_an_unknown_version_is_refused_and_the_connection_goes_on(real_time_server):
    ws = raw(real_time_server)
    assert hello(ws)["role"] == "command"
    ws.send('{"t":"stand","v":2}')
    assert answer(ws) == {"t": "error", "v": 1, "code": "unknown_version", "field": "v"}
    ws.send('{"t":"stand","v":1}')
    m = read_until(ws, lambda m: m["t"] == "state" and m["state"] == "standing up")
    assert m["moving"] is True
    ws.close()


def test_a_second_client_may_read_and_is_refused_when_it_commands(server):
    a = BodyClient(server.url).connect()
    assert a.role == "command"
    assert a.do_stand()
    b = BodyClient(server.url).connect()          # asks for the command too
    assert b.role == "watch"
    b.sync()                                       # it reads: telemetry arrives
    assert b.state == "standing" and b.telemetry is not None
    b.twist(0.05, 0.0, 0.0)
    with pytest.raises(ProtocolError) as e:
        for _ in b.messages(keep_alive=False):
            pass
    assert e.value.code == "not_commander"
    # the body did not obey it: it still stands
    a.run_for(1.5)
    assert a.state == "standing"
    # when the commander goes, the next hello of the other may take the command
    a.close()
    wait_for(lambda: server.call(lambda: server.server.commander) is None)
    b.hello()
    for m in b.messages(keep_alive=False):
        if m["t"] == "hello":
            break
    assert b.role == "command"
    b.close()


def test_a_malformed_text_is_refused_and_the_connection_goes_on(real_time_server):
    ws = raw(real_time_server)
    assert hello(ws)["t"] == "hello"
    cases = [("{not json", "bad_json"), ("[]", "bad_json"), ("", "bad_json"), ('{"t":"dance","v":1}', "unknown_message"),
             ('{"t":"twist","v":1,"vx":9,"vy":0,"wz":0}', "out_of_range"), ('{"t":"twist","v":1}', "missing_field"),
             ('{"t":"stand"}', "missing_field"), (" " * 1025 + '{"t":"stand","v":1}', "too_long"),
             ('{"t":"stand","v":1,"x":' + "[" * 9 + "]" * 9 + "}", "too_deep"), (b"\x00\x01binary", "bad_json")]
    for text, code in cases:
        ws.send(text)
        m = answer(ws)
        assert m["code"] == code, (text, m)
    ws.send('{"t":"stand","v":1}')                 # and it is still the same connection, and the same commander
    assert read_until(ws, lambda m: m["t"] == "state" and m["state"] == "standing up")["moving"] is True
    ws.close()


def test_a_frame_over_the_limit_closes_the_connection(server):
    ws = raw(server)
    hello(ws)
    ws.send(" " * (bodyserver.MAX_FRAME + 1))
    with pytest.raises(Exception) as e:
        while True:
            ws.recv(timeout=15)
    assert "1009" in str(e.value)


def test_the_order_and_the_token(server):
    ws = raw(server)
    ws.send('{"t":"stand","v":1}')                 # before the hello
    assert answer(ws)["code"] == "no_session"
    ws.send('{"t":"stop","v":1}')
    assert answer(ws)["code"] == "no_session"
    ws.send('{"t":"hello","v":1,"token":"wrong"}')
    assert answer(ws)["code"] == "bad_token"
    ws.send('{"t":"hello","v":1}')
    assert answer(ws)["code"] == "bad_token"
    ws.close()
    with pytest.raises(ProtocolError):
        BodyClient(server.url, token="wrong").connect()
    w = BodyClient(server.url, role="watch").connect()   # a client that asks only to read is never the commander
    assert w.role == "watch"
    c = BodyClient(server.url).connect()
    assert c.role == "command"
    w.close()
    c.close()


def test_the_emulated_body_listens_on_loopback_only(server):
    sockets = server.call(lambda: [s.getsockname() for s in server.server._server.sockets])
    assert sockets and all(s[0] == "127.0.0.1" for s in sockets), sockets
    for host in ("0.0.0.0", "", "::", "localhost", socket.gethostbyname(socket.gethostname())):
        with pytest.raises(ValueError):
            bodyserver.BodyServer(host=host)
    assert server.url.startswith("ws://127.0.0.1:")


def test_a_fifth_client_is_turned_away(server):
    clients = [BodyClient(server.url, role="watch").connect() for _ in range(bodyserver.MAX_CLIENTS)]
    extra = connect(server.url, open_timeout=10, legacy=True)
    with pytest.raises(Exception) as e:
        extra.recv(timeout=15)
    assert "1013" in str(e.value)
    for c in clients:
        c.close()


def test_walk_stand_and_sit_through_the_client(walk_server):
    c = BodyClient(walk_server.url).connect()
    assert c.do_walk(0.05, 0.0, 0.0, 2.0)          # stands up by itself, walks, stops
    assert c.state == "standing"
    assert c.do_pose(0.06, 0.0, 0.05, 0.0)
    assert not c.do_pose(0.06, 0.9, 0.9, 0.0)      # a pose the legs cannot make is refused by the body, with an event
    assert c.events[-1]["event"] == "pose_refused" and c.state == "standing"
    assert c.do_sit()
    assert c.state == "rest"
    c.close()


def test_brodyctl_exit_codes(walk_server, capsys):
    assert brodyctl(["--url", walk_server.url, "--token", "emu", "stand"]) == 0
    out = capsys.readouterr().out
    assert "state=standing" in out and "brodyctl: stand: done" in out
    assert brodyctl(["--url", walk_server.url, "--token", "emu", "walk", "0.05", "0", "0", "--for", "2"]) == 0
    assert brodyctl(["--url", walk_server.url, "--token", "emu", "stop"]) == 0
    assert brodyctl(["--url", walk_server.url, "--token", "emu", "pose", "0.06", "0", "0.05", "0"]) == 0
    assert brodyctl(["--url", walk_server.url, "--token", "emu", "walk", "5", "0", "0", "--for", "1"]) == 1   # out of range: the body says no
    assert brodyctl(["--url", walk_server.url, "--token", "emu", "sit"]) == 0
    assert brodyctl(["--url", walk_server.url, "--token", "wrong", "stand"]) == 3
    assert brodyctl(["--url", "ws://127.0.0.1:1", "stand"]) == 3
    assert brodyctl(["--url", walk_server.url, "--token", "emu", "watch", "--for", "1"]) == 0


def test_brodyctl_emu_starts_its_own_body():
    assert brodyctl(["--emu", "--speed", "20", "--no-floor", "stand"]) == 0
