"""The emulated body on a WebSocket: the world of emu/world.py (the C body on fake servos, with the floor under it)
answers to the body protocol (docs/campaign/body-protocol.md) as the real one will.

    python emu/bodyserver.py [--port 8765] [--speed 1] [--token emu] [--no-floor] [--seed 1]

It listens on 127.0.0.1 and on no other address. Each text frame goes through the C codec (body/src/codec.c, the one
of the firmware) into the link of the body, and what the link sends comes back through the same codec. The
clock of the body is the virtual clock, advanced in step with the wall clock times `speed`: with speed 1 the body
lives in real time; a large speed makes the body's seconds short (the machine may not keep up, and then the body
runs as fast as it can: a client counts in the body's time, which is in every message, never in its own). What this
layer does and the C link does not: the roles (one commander, the others read), the token, the order (a hello
first), the errors of the contract. Everything else is the C body, untouched.

Not here: TLS, a real secret, limits on how often a client may send. The token is a fixed word (default `emu`)."""
import asyncio
import hmac
import pathlib
import sys
import threading
import time
import traceback

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import bodycodec as codec  # noqa: E402
import brodylib as bl  # noqa: E402
import world as world_mod  # noqa: E402

HOST = "127.0.0.1"          # the only address the emulated body listens on
DEFAULT_PORT = 8765
DEFAULT_TOKEN = "emu"
MAX_CLIENTS = 4
MAX_FRAME = 4096            # a larger frame closes the connection (1009); between 1024 and 4096 it is `too_long`
LINK_TIMEOUT_US = 5_000_000  # body/src/link.c: the session closes after this much silence
STEP_US = 20_000            # the most virtual time run before the loop gives the other tasks a turn
QUEUE = 4000                # messages waiting for one client


class _Client:
    def __init__(self, ws):
        self.ws = ws
        self.hello = False
        self.queue = asyncio.Queue(QUEUE)


class BodyServer:
    def __init__(self, port=0, speed=1.0, token=DEFAULT_TOKEN, floor=True, seed=1, host=HOST, origins=(None,)):
        if host != HOST:
            raise ValueError("the emulated body listens on %s only, not on %r" % (HOST, host))
        if not speed > 0:
            raise ValueError("speed must be positive")
        self.port, self.speed, self.token, self.seed, self.origins = port, float(speed), token, seed, list(origins)
        if floor:
            import scenario  # the floor, the battery and the senses of the scenarios
            self.sim = scenario.Sim(seed)
            self.world = self.sim.world
        else:
            self.sim = None
            self.world = world_mod.World(noise_seed=seed)
        self.world.on_out = self._on_out
        self.clients = []
        self.commander = None
        self._pending = []
        self._last_rx_us = None      # the clock of the body when the commander last spoke
        self._wall0 = None
        self._server = None
        self._pump_task = None
        self._stop = None

    # --- time ------------------------------------------------------------------------------------
    def _target_us(self):
        return int((time.monotonic() - self._wall0) * self.speed * 1e6)

    def _advance(self, budget_s=0.03):
        """Run the body up to what the wall clock says (a little at a time, within `budget_s` of wall time)."""
        w, end = self.world, time.monotonic() + budget_s
        target = self._target_us()
        while w.clock.now < target:
            w.run_until(min(target, w.clock.now + STEP_US))
            if time.monotonic() > end:
                break
        if self.sim is not None:   # what the scenarios keep for their run folder: not wanted here
            del self.sim.ticks[:], self.sim.frames[:], self.sim.floor_events[:]
        self._flush()
        return w.clock.now >= target

    async def _pump(self):
        try:
            while True:
                caught_up = self._advance()
                await asyncio.sleep(0.002 if caught_up else 0.001)   # (a body that cannot keep up still lets the other threads in)
        except asyncio.CancelledError:
            raise
        except Exception:
            traceback.print_exc()   # a body that stopped must not look like a body that is alive and silent
            for c in list(self.clients):
                await c.ws.close(1011, "the emulated body failed")
            raise

    # --- messages out ----------------------------------------------------------------------------
    def _on_out(self, m):
        self._pending.append((m.kind == bl.MSG_TELEMETRY, codec.encode(m)))

    def _flush(self):
        pending, self._pending = self._pending, []
        for is_telemetry, text in pending:
            for c in self.clients:
                if c.hello:
                    self._put(c, text, droppable=is_telemetry)

    def _put(self, c, text, droppable=False):
        try:
            c.queue.put_nowait(text)
        except asyncio.QueueFull:
            if not droppable:   # a state or an event that cannot be delivered: the client is too slow, it must start again
                c.queue.put_nowait(None)

    async def _writer(self, c):
        try:
            while True:
                text = await c.queue.get()
                if text is None:
                    await c.ws.close(1013, "too slow")
                    return
                await c.ws.send(text)
        except Exception:   # the connection went away: the handler sees it too
            return

    # --- one client ------------------------------------------------------------------------------
    async def _handler(self, ws):
        if len(self.clients) >= MAX_CLIENTS:
            await ws.close(1013, "too many clients")
            return
        c = _Client(ws)
        self.clients.append(c)
        writer = asyncio.create_task(self._writer(c))
        try:
            async for frame in ws:
                self._advance()
                self._on_frame(c, frame)
                self.world.run_until(self.world.clock.now)   # what the message does at once (the state it makes)
                self._flush()
        except Exception as e:  # noqa: BLE001  (a closed connection ends the loop; nothing else may stop the server)
            if type(e).__module__.split(".")[0] != "websockets":
                raise
        finally:
            self.clients.remove(c)
            if self.commander is c:
                self.commander = None
            writer.cancel()

    def _reply(self, c, text):
        self._put(c, text)

    def _error(self, c, code, field=None):
        self._reply(c, codec.encode_error(code, field))

    def _on_frame(self, c, frame):
        if isinstance(frame, bytes):
            return self._error(c, "bad_json")
        try:
            d = codec.decode(frame)
        except codec.Refused as e:
            return self._error(c, e.code, e.field or None)
        if d.kind == "hello":
            return self._on_hello(c, d)
        if not c.hello:
            return self._error(c, "no_session")
        if c is not self.commander:
            return self._error(c, "not_commander")
        self._to_body(c, d)

    def _on_hello(self, c, d):
        if not hmac.compare_digest(d.token.encode(), self.token.encode()):
            return self._error(c, "bad_token", "token")
        was = (c.hello, self.commander is c)
        c.hello = True
        if self.commander is None and not d.watch:
            self.commander = c
        if was != (True, self.commander is c):   # the first hello, and a hello that changes the role: a keep-alive is not answered
            self._reply(c, codec.encode_hello(self.commander is not c, "emu"))
        if self.commander is c:
            self._to_body(c, d)

    def _to_body(self, c, d):
        now = self.world.clock.now
        if self.world.send(d.kind, **d.fields):
            self._last_rx_us = now
        elif self._last_rx_us is None or now - self._last_rx_us >= LINK_TIMEOUT_US:
            self._error(c, "no_session")   # the body closed the session (5 s of silence): a hello opens it again
        else:
            self._error(c, "queue_full")

    # --- life ------------------------------------------------------------------------------------
    async def start(self):
        from websockets.asyncio.server import serve
        self._wall0 = time.monotonic()
        self._server = await serve(self._handler, HOST, self.port, max_size=MAX_FRAME, origins=self.origins)
        self.port = self._server.sockets[0].getsockname()[1]
        self._pump_task = asyncio.create_task(self._pump())
        return self.port

    async def stop(self):
        self._pump_task.cancel()
        self._server.close()
        await self._server.wait_closed()

    async def serve_forever(self):
        await self.start()
        await asyncio.Event().wait()


class ThreadedServer:
    """A BodyServer in a thread of its own, for the tests and for the client of the same process:
    `with ThreadedServer(speed=50) as s:` gives `s.url`; `s.call(fn)` runs fn() in the thread of the server."""

    def __init__(self, **kw):
        self.server = BodyServer(**kw)
        self._loop = None
        self._ready = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._error = None

    def _run(self):
        async def main():
            self._loop = asyncio.get_running_loop()
            self._stop = asyncio.Event()
            try:
                await self.server.start()
            except Exception as e:  # noqa: BLE001
                self._error = e
                self._ready.set()
                return
            self._ready.set()
            await self._stop.wait()
            await self.server.stop()
        asyncio.run(main())

    def __enter__(self):
        self._thread.start()
        self._ready.wait(30)
        if self._error:
            raise self._error
        return self

    def __exit__(self, *exc):
        self._loop.call_soon_threadsafe(self._stop.set)
        self._thread.join(30)

    @property
    def port(self):
        return self.server.port

    @property
    def url(self):
        return "ws://%s:%d" % (HOST, self.server.port)

    def call(self, fn):
        """Run fn() in the thread of the server, between two of its turns, and return what it returns."""
        done, box = threading.Event(), []

        def run():
            try:
                box.append(fn())
            finally:
                done.set()
        self._loop.call_soon_threadsafe(run)
        done.wait(30)
        return box[0] if box else None


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="The emulated body on a WebSocket, on 127.0.0.1 (docs/campaign/body-protocol.md).")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="0 picks a free one (default %(default)s)")
    ap.add_argument("--speed", type=float, default=1.0, help="body seconds for each wall second (default 1)")
    ap.add_argument("--token", default=DEFAULT_TOKEN)
    ap.add_argument("--no-floor", action="store_true", help="no floor under the body: no senses, a body that carries no load")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    srv = BodyServer(a.port, a.speed, a.token, floor=not a.no_floor, seed=a.seed)

    async def run():
        port = await srv.start()
        print("listening on ws://%s:%d (speed %g, token %r)" % (HOST, port, a.speed, a.token), flush=True)
        await asyncio.Event().wait()
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
