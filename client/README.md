# client

The Python package `brody` (a client of the [body protocol](../docs/campaign/body-protocol.md), version 1) and the command `brodyctl`. Tests in `tests/`. It needs `websockets` (pinned in `requirements.txt`).

```
client/brodyctl [--url ws://HOST:PORT | --emu] [--token T] [--speed N] [--no-floor] [--telemetry-every S] COMMAND
```

| Command | What it does | Exit 0 when |
|---|---|---|
| `stand` | stand up | the body is standing |
| `sit` | lie down | the body is at rest |
| `stop` | stop walking now | the body is not walking (standing or at rest) |
| `walk VX VY WZ --for SECONDS` | stand up if needed, walk for that many seconds of the body's time at VX, VY (m/s) and WZ (rad/s), and stop | it was seen walking and is standing at the end |
| `pose Z ROLL PITCH YAW` | stand up if needed, give the height (m) and the tilt (rad) | no `pose_refused` came and the body settled in the pose (standing, not moving) |
| `watch [--for SECONDS] [--read-only]` | print the states, the events and the telemetry | the time is up (with `--for`) |

Exit status: 0 the body did what was asked, 1 it did not (or an error of the protocol came), 2 a wrong command line, 3 the body could not be reached or refused the session. Every state, event and error is printed; the telemetry once in `--telemetry-every` seconds of the body's time (default 1; 0 prints all of it, -1 none).

`--url` is the body to drive (also `BRODY_URL`; `ws://127.0.0.1:8765` by default) and `--token` its token (`BRODY_TOKEN`). `--emu` starts an emulated body of its own on a free port (`emu/bodyserver.py` in a child process, from this checkout), uses it and stops it; `--speed` is its speed (default 1: a stand-up takes 5 s). Each `--emu` run starts a body at rest.

```
$ client/brodyctl --emu --speed 4 walk 0.05 0 0 --for 5
    0.17s state=standing up moving=yes fault=None
    ...
    5.31s state=standing moving=no fault=None
    ...
brodyctl: walk: done (state standing)
```

`watch` takes the command (it says `hello` every second, as a server that is there would, so the body keeps sending); `watch --read-only` only reads, and so sees nothing until a commander has opened the session (this is how the body's link works: see the contract).

## In Python

```python
from brody import BodyClient

with BodyClient("ws://127.0.0.1:8765", token="emu") as body:    # connects and says hello
    body.do_stand()                                              # True if the body stands
    body.twist(0.05, 0.0, 0.0)
    for msg in body.messages(twist=(0.05, 0.0, 0.0)):            # the keep-alive of a walk: a twist with every telemetry
        if body.time_us > 10_000_000:
            break
```

`messages()` yields every message of the body as a dict, renews the velocity (when asked) and says `hello` at least once a second of the body's time; it raises `ProtocolError` on an `error` message. `wait_state(names, seconds)`, `run_for(seconds)`, and the methods `stand`, `sit`, `stop`, `twist`, `pose` send one message each. All the waits count in the time of the body (`time_us` in its messages), not in the time of the PC.

The tests (`tests/test_client_protocol.py`) start an emulated body in a thread (`emu/bodyserver.py`). They check, among others: no velocity for 0.5 s stops the walk; a connection lost for 5 s sits the body down; a message of an unknown version is refused and the connection goes on; a second client may read and is refused when it commands; a malformed text is refused and the connection goes on; the body listens on 127.0.0.1 only.
