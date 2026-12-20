import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "client"))
sys.path.insert(0, str(ROOT / "emu"))

import bodyserver  # noqa: E402

# Fast enough that the seconds of the body (a stand takes 5, the lost link 5) take a fraction of a second on the wall; the
# tests wait on messages and on the time the body puts in them, never on the wall clock.
SPEED = 10.0
# A velocity is valid for 0.5 s of the body's time and a client renews it every 0.1 s: the message takes some wall time to
# come and go, and the faster the body runs the more body time that is. Walking tests run it slowly enough that a delay of
# 100 ms of wall time on a loaded machine does not matter.
WALK_SPEED = 4.0


@pytest.fixture
def server():
    """An emulated body with no floor (it runs about 15 times faster than real time that way), on a free port."""
    with bodyserver.ThreadedServer(speed=SPEED, floor=False) as s:
        yield s


@pytest.fixture
def walk_server():
    with bodyserver.ThreadedServer(speed=WALK_SPEED, floor=False) as s:
        yield s


@pytest.fixture
def real_time_server():
    """The body in real time, for the tests that send raw texts by hand and do not keep it company: the link of the body
    is lost after 5 s of its time without a message, and at speed 1 that is 5 s of the wall too."""
    with bodyserver.ThreadedServer(speed=1.0, floor=False) as s:
        yield s
