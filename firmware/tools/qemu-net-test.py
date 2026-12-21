#!/usr/bin/env python3
"""Boot the firmware (the QEMU configuration, make qemu-build) in Espressif's QEMU and judge its server with the
project's own client (client/brody), task 5.1 part c.

  qemu-net-test.py BUILD_DIR [--docker-image IMAGE] [--timeout SECONDS] [--log FILE]

BUILD_DIR holds flash_image.bin. QEMU runs where the SDK is: in the Docker image (--docker-image, the port forwarded out
of the container to 127.0.0.1) or, with no image, as a program of this PC. The client runs on this PC with the packages of
requirements.txt (websockets 17.4, in the venv of the repository): nothing is downloaded. The chip's port 8765 is
forwarded by QEMU's user network to a free port of this PC.

It checks, with BodyClient and, where a client call cannot say it, with the connection under it: the hello and its answer,
the state and the telemetry at about 10 Hz, the roles, a wrong token, the fifth connection (1013), the role free after
the commander leaves, a binary frame, the limits of a text, a `stand` on a body whose servos do not answer, and brodyctl
itself. It reads the console of the firmware for the count of overruns of the control task. One summary line at the end;
exit 0 only if everything passed."""
import argparse
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "client"))

from websockets.exceptions import ConnectionClosed  # noqa: E402
from websockets.sync.client import connect  # noqa: E402

from brody import BodyClient, ProtocolError  # noqa: E402

TOKEN = "emu"
STATS = re.compile(r"brody: state=(\d+) cycles=(\d+) overruns=(\d+) .*clients=(\d+) lost=(\d+) stack free: control=(\d+) httpd=(\d+) pump=(\d+)")
OVERRUN = re.compile(r"W \(\d+\) brody: overrun ")


class Console:
    """QEMU running, its console read in a thread."""

    def __init__(self, cmd, log):
        self.lines, self.t0 = [], time.monotonic()
        self.log = log
        self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                  text=True, errors="replace", bufsize=1)
        self.t = threading.Thread(target=self._read, daemon=True)
        self.t.start()

    def _read(self):
        for ln in self.p.stdout:
            self.lines.append(ln.rstrip("\r\n"))

    def wait_for(self, pattern, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if any(re.search(pattern, x) for x in list(self.lines)):
                return True
            if self.p.poll() is not None:
                break
            time.sleep(0.2)
        return False

    def stop(self, name=None):
        if name:
            subprocess.run(["docker", "rm", "-f", name], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.p.kill()
        self.t.join(5)
        if self.log:
            Path(self.log).write_text("\n".join(self.lines) + "\n")


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


results = []


def check(name, fn):
    t = time.monotonic()
    try:
        detail = fn()
        results.append((name, True, detail or ""))
        print(f"PASS {name}" + (f": {detail}" if detail else "") + f"  ({time.monotonic() - t:.1f} s)", flush=True)
    except Exception as e:  # noqa: BLE001  (every failure is a line of the summary, not the end of the test)
        results.append((name, False, f"{type(e).__name__}: {e}"))
        print(f"FAIL {name}: {type(e).__name__}: {e}", flush=True)


def need(cond, text):
    if not cond:
        raise AssertionError(text)


def read_until(c, pred, seconds):
    """Messages of the body, until pred(msg) is true; the message, or None after `seconds` of the wall clock."""
    end = time.monotonic() + seconds
    c.recv_timeout_s = 2.0
    while time.monotonic() < end:
        try:
            for m in c.messages(keep_alive=True):
                if pred(m):
                    return m
                if time.monotonic() > end:
                    break
        except TimeoutError:
            continue
    return None


def run(url, console, args):
    commander = BodyClient(url, TOKEN, role="command", recv_timeout_s=5.0)
    watchers = []
    clients = [commander]

    def t_hello():
        commander.connect()
        need(commander.role == "command", f"role {commander.role!r}, wanted 'command'")
        commander.hello()
        ans = None
        for _ in range(20):
            m = commander._recv()
            commander._note(m)
            if m.get("t") == "hello":
                ans = m
                break
        need(ans is not None, "no answer to the hello")
        need(ans["role"] == "command" and ans.get("body") and ans["time_us"] > 0, f"the answer: {ans}")
        return f"body {ans['body']!r}, role {ans['role']}, clock {ans['time_us']} us"

    def t_state_telemetry():
        tel, first, last = 0, None, None
        t0 = time.monotonic()
        end = t0 + 6.0
        for m in commander.messages(keep_alive=True):
            if m["t"] == "telemetry":
                tel += 1
                first = first if first is not None else m["time_us"]
                last = m["time_us"]
            if time.monotonic() >= end:
                break
        wall = time.monotonic() - t0
        need(tel >= 20, f"{tel} telemetry messages in {wall:.1f} s")
        body_rate = (tel - 1) / ((last - first) / 1e6)
        need(8.0 <= body_rate <= 12.0, f"telemetry at {body_rate:.1f} Hz of the body's clock, wanted about 10")
        need(commander.state == "rest" and commander.telemetry["overruns"] == 0,
             f"state {commander.state!r}, overruns in telemetry {commander.telemetry['overruns']}")
        return f"{tel} telemetry in {wall:.1f} s wall, {body_rate:.1f} Hz of the body's clock, state {commander.state}"

    def t_second_client():
        w = BodyClient(url, TOKEN, role="command", recv_timeout_s=5.0).connect()
        clients.append(w)
        watchers.append(w)
        need(w.role == "watch", f"the second client got {w.role!r}")
        w.stand()
        try:
            for _ in w.messages(keep_alive=False):
                pass
        except ProtocolError as e:
            need(e.code == "not_commander", f"error {e.code!r}")
            need(w.state is not None or True, "")
            return "role watch; a stand gets not_commander"
        raise AssertionError("no error for a command from a watcher")

    def t_bad_token():
        try:
            BodyClient(url, "not-the-token", recv_timeout_s=5.0).connect()
        except ProtocolError as e:
            need(e.code == "bad_token", f"error {e.code!r}")
            return "bad_token"
        raise AssertionError("a wrong token was accepted")

    def t_fifth():
        # four are open now (the commander, the watcher of the previous test, and two more); a fifth is closed with 1013
        while len([c for c in clients if c._ws is not None]) < 4:
            n = BodyClient(url, TOKEN, recv_timeout_s=5.0).connect()
            clients.append(n)
            watchers.append(n)
        codes = []
        for _ in range(2):
            with connect(url, open_timeout=10) as ws:
                try:
                    ws.recv(timeout=5)
                    raise AssertionError("a fifth connection got a message")
                except ConnectionClosed as e:
                    codes.append(e.rcvd.code if e.rcvd else None)
        need(codes == [1013, 1013], f"close codes {codes}")
        got = commander.run_for(1.0)
        need(any(m["t"] == "telemetry" for m in got), "the first connection stopped getting telemetry")
        return "closed with 1013 (twice); the others keep their telemetry"

    def t_role_freed():
        commander.close()
        n = None
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            n = BodyClient(url, TOKEN, role="command", recv_timeout_s=5.0)
            try:
                n.connect()
            except ConnectionError:
                time.sleep(0.2)     # the place of the commander is not free yet: the socket is still closing
                continue
            if n.role == "command":
                break
            n.close()
            time.sleep(0.2)
        need(n is not None and n.role == "command", "the role was not free after the commander left")
        clients.append(n)
        # a watcher that already said hello is not promoted by itself
        got = watchers[0].run_for(0.5)
        need(watchers[0].role == "watch", "a watcher was promoted")
        return "the next hello got `command`; the old watcher stayed `watch`"

    def t_binary():
        c = clients[-1]
        c._ws.send(b"\x00\x01\x02")
        try:
            for _ in c.messages(keep_alive=False):
                pass
        except ProtocolError as e:
            need(e.code == "bad_json", f"error {e.code!r}")
            return "bad_json"
        raise AssertionError("no error for a binary frame")

    def t_limits():
        for w in clients[:-1]:      # places for the raw connections below
            w.close()
        time.sleep(0.5)
        c = clients[-1]
        c._ws.send('{"t":"hello","v":1,"token":"' + "a" * 1100 + '"}')
        try:
            for _ in c.messages(keep_alive=False):
                pass
        except ProtocolError as e:
            need(e.code == "too_long", f"error {e.code!r}")
        else:
            raise AssertionError("no error for a text of 1100 bytes")
        with connect(url, open_timeout=10) as ws:
            ws.send("x" * 5000)
            try:
                ws.recv(timeout=5)
                raise AssertionError("a frame of 5000 bytes was not refused")
            except ConnectionClosed as e:
                need(e.rcvd is not None and e.rcvd.code == 1009, f"close code {e.rcvd.code if e.rcvd else None}")
        return "1100 bytes: too_long; a frame of 5000 bytes: closed with 1009"

    def t_brodyctl():
        for w in clients:
            w.close()
        time.sleep(0.5)
        p = subprocess.run([sys.executable, str(ROOT / "client" / "brodyctl"), "--url", url, "--token", TOKEN, "sit"],
                           capture_output=True, text=True, timeout=60)
        out = (p.stdout + p.stderr).strip().splitlines()
        line = out[-1] if out else ""
        need(p.returncode == 0 and "done" in line, f"exit {p.returncode}: {line}")
        return f"`brodyctl sit` exit 0: {line}"

    def t_stand_silent():
        # What the emulator does when no servo answers (the scenario servo_silent, with every servo silent from the start):
        # the first stand powers the servos, bus 0 does not answer for 3 cycles -> event bus_fault (servo 11) and the state
        # `fault`; a second stand -> stand_refused; a sit -> sit_refused; the body stays in `fault`.
        c = BodyClient(url, TOKEN, role="command", recv_timeout_s=5.0).connect()
        clients.append(c)
        c.stand()
        fault = read_until(c, lambda m: m["t"] == "state" and m["state"] == "fault", 20)
        need(fault is not None and fault["fault"] == "bus_fault", f"no fault `bus_fault` after a stand (state {c.state!r}, events {c.events})")
        c.run_for(0.5)
        bus = [e for e in c.events if e["event"] == "bus_fault"]
        need(bus and bus[0]["bus"] == 0 and bus[0]["servo"] == 11, f"events {c.events}")
        c.stand()
        need(read_until(c, lambda m: m["t"] == "event" and m["event"] == "stand_refused", 10) is not None, f"no stand_refused (events {c.events})")
        c.sit()
        need(read_until(c, lambda m: m["t"] == "event" and m["event"] == "sit_refused", 10) is not None, f"no sit_refused (events {c.events})")
        c.run_for(1.0)
        need(c.state == "fault", f"state {c.state!r}")
        return f"stand: bus_fault (servo {bus[0]['servo']}, bus {bus[0]['bus']}), state fault; stand: stand_refused; sit: sit_refused; failed packets {c.telemetry['failed_packets']}"

    for name, fn in [
        ("hello and its answer", t_hello),
        ("state and telemetry at 10 Hz", t_state_telemetry),
        ("a second client watches, and a command is not_commander", t_second_client),
        ("a wrong token is bad_token", t_bad_token),
        ("a fifth connection is closed with 1013", t_fifth),
        ("a commander that leaves frees the role", t_role_freed),
        ("a binary frame is bad_json", t_binary),
        ("the limits of a text", t_limits),
        ("brodyctl against the firmware", t_brodyctl),
        ("a stand on a body whose servos do not answer", t_stand_silent),
    ]:
        check(name, fn)
    for c in clients:
        c.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("build", type=Path)
    ap.add_argument("--docker-image")
    ap.add_argument("--timeout", type=int, default=240, help="seconds for the chip to boot and the server to listen")
    ap.add_argument("--log", type=Path)
    a = ap.parse_args()

    image = (a.build / "flash_image.bin").resolve()
    if not image.exists():
        print(f"qemu-net-test: {image} is missing (make -C firmware qemu-build)", file=sys.stderr)
        return 2
    port = free_port()
    name = None
    qemu = ["qemu-system-xtensa", "-nographic", "-machine", "esp32s3", "-m", "16M"]
    if a.docker_image:
        name = f"brody-qemu-{port}"
        inside = "/work/" + str(image.relative_to(ROOT))
        import os
        cmd = ["docker", "run", "--rm", "--name", name, "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/work/build/idf-home",
               "-v", f"{ROOT}:/work", "-p", f"127.0.0.1:{port}:{port}", a.docker_image] + qemu + [
               "-drive", f"file={inside},if=mtd,format=raw", "-nic", f"user,model=open_eth,hostfwd=tcp::{port}-:8765"]
    else:
        cmd = qemu + ["-drive", f"file={image},if=mtd,format=raw", "-nic", f"user,model=open_eth,hostfwd=tcp:127.0.0.1:{port}-:8765"]
    print("+", " ".join(cmd), flush=True)
    console = Console(cmd, a.log)
    try:
        if not console.wait_for(r"brody-server: listening on port 8765", a.timeout):
            print("qemu-net-test: FAILED: the server did not report that it listens\n" + "\n".join(console.lines[-15:]))
            return 1
        console.wait_for(r"got address", 30)
        up = next((x for x in console.lines if "got address" in x), None)
        print(f"firmware up in {time.monotonic() - console.t0:.0f} s; {up.split('brody-net: ')[-1] if up else 'no address line'}", flush=True)
        run(f"ws://127.0.0.1:{port}", console, a)
        # the stats line is every 5 s: wait for one that has seen the clients leave, for the count of overruns
        time.sleep(6)
    finally:
        console.stop(name)
    stats = [m for m in (STATS.search(x) for x in console.lines) if m]
    busy = [m for m in stats if int(m.group(4)) > 0]
    overruns = max((int(m.group(3)) for m in stats), default=-1)
    warn = [x for x in console.lines if OVERRUN.search(x)]
    stacks = ", ".join(f"{k} {v}" for k, v in zip(("control", "httpd", "pump"), (stats[-1].group(i) for i in (6, 7, 8)))) if stats else "?"
    failed = [n for n, ok, _ in results if not ok]
    problems = []
    if not busy:
        problems.append("no stats line of the firmware while a client was connected")
    if overruns != 0 or warn:
        problems.append(f"overruns: {overruns}, warning lines: {len(warn)}")
    passed = len(results) - len(failed)
    print(f"firmware console: {len(stats)} stats lines, {len(busy)} with clients connected; overruns of the control task: {overruns}; "
          f"lost messages: {stats[-1].group(5) if stats else '?'}; stack never used (bytes) at the end: {stacks}")
    print(f"qemu-net-test: {passed} passed, {len(failed)} failed; overruns {overruns}" + (f"; FAILED: {'; '.join(failed + problems)}" if failed or problems else ""))
    return 0 if not failed and not problems else 1


if __name__ == "__main__":
    sys.exit(main())
