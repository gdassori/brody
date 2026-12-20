"""brodyctl: drive a body (the real one, or an emulated one) from the command line.

    brodyctl [--url ws://HOST:PORT | --emu] [--token T] COMMAND ...

Commands: stand, sit, stop, walk VX VY WZ --for SECONDS, pose Z ROLL PITCH YAW, watch [--for SECONDS] [--read-only].
The exit status is 0 only if the body did what was asked (the state that the command expects was reached); 1 if
it did not, 2 for a command line that is wrong, 3 if the body could not be reached or refused the session."""
import argparse
import atexit
import os
import pathlib
import subprocess
import sys

from .client import BodyClient, ProtocolError

REPO = pathlib.Path(__file__).resolve().parents[2]
DEFAULT_URL = "ws://127.0.0.1:8765"


def start_emulator(speed=1.0, token="emu", floor=True):
    """An emulated body of its own on a free port of this PC (emu/bodyserver.py in a child process). Returns
    (url, stop), where stop() ends the process."""
    cmd = [sys.executable, str(REPO / "emu" / "bodyserver.py"), "--port", "0", "--speed", str(speed), "--token", token]
    if not floor:
        cmd.append("--no-floor")
    if not (REPO / "build" / "libbrody.so").exists():
        subprocess.run(["make", "-C", str(REPO / "emu"), "shared"], check=True, stdout=subprocess.DEVNULL)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, env={**os.environ, "PYTHONUNBUFFERED": "1"})

    def stop():
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                proc.kill()
    atexit.register(stop)
    line = proc.stdout.readline()
    if not line.startswith("listening on "):
        stop()
        raise RuntimeError("the emulated body did not start: %r" % line)
    return line.split()[2], stop


def show(msg, state):
    """One line for a message of the body; the telemetry once in `every` seconds of the body's time."""
    t, us = msg.get("t"), msg.get("time_us", 0)
    stamp = "%8.2fs" % (us / 1e6)
    if t == "telemetry":
        if state["every"] < 0 or us - state["last_tel"] < state["every"] * 1e6:
            return
        state["last_tel"] = us
        touch = "".join(str(x) for x in msg["foot_touch"]) if msg["sensors"] & 1 else "-"
        print("%s telemetry state=%s moving=%s volt=%.2f hottest=%.1fC(servo %d) contact=%s touch=%s overruns=%d"
              % (stamp, msg["state"], "yes" if msg["moving"] else "no", msg["voltage_v"], msg["hottest_c"],
                 msg["hottest_servo"], "".join(str(x) for x in msg["contact"]), touch, msg["overruns"]), flush=True)
    elif t == "state":
        print("%s state=%s moving=%s fault=%s" % (stamp, msg["state"], "yes" if msg["moving"] else "no", msg["fault"]), flush=True)
    elif t == "event":
        print("%s event=%s servo=%s bus=%s state=%s" % (stamp, msg["event"], msg["servo"], msg["bus"], msg["state"]), flush=True)
    elif t == "hello":
        if not state.get("hello_shown"):   # every hello is answered: the keep-alive is not worth a line
            state["hello_shown"] = True
            print("%8.2fs hello role=%s body=%s" % (msg.get("time_us", 0) / 1e6, msg["role"], msg["body"]), flush=True)
    elif t == "error":
        print("         error code=%s field=%s" % (msg["code"], msg.get("field")), flush=True)
    else:
        print("         %s" % msg, flush=True)


def build_parser():
    ap = argparse.ArgumentParser(prog="brodyctl", description=__doc__.split("\n\n")[0],
                                 epilog="Exit status: 0 the body did what was asked, 1 it did not, 2 wrong command line, 3 no session.")
    ap.add_argument("--url", help="the body to drive (default %s, or BRODY_URL)" % DEFAULT_URL)
    ap.add_argument("--emu", action="store_true", help="start an emulated body of its own, use it, stop it")
    ap.add_argument("--speed", type=float, default=1.0, help="with --emu: body seconds for each wall second (default 1)")
    ap.add_argument("--no-floor", action="store_true", help="with --emu: no floor under the body (faster, no senses)")
    ap.add_argument("--token", help="the token of the body (default: BRODY_TOKEN, or 'emu' with --emu)")
    ap.add_argument("--telemetry-every", type=float, default=1.0, metavar="S",
                    help="print a telemetry line every S seconds of the body's time (0: all of them, -1: none; default 1)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("stand", help="stand up; ok when the body stands")
    sub.add_parser("sit", help="lie down; ok when the body is at rest")
    sub.add_parser("stop", help="stop walking now; ok when the body is not walking")
    w = sub.add_parser("walk", help="walk at VX VY WZ (m/s, m/s, rad/s) for some seconds, standing up first if needed")
    for n in ("vx", "vy", "wz"):
        w.add_argument(n.upper(), type=float)
    w.add_argument("--for", dest="seconds", type=float, required=True, metavar="SECONDS", help="seconds of the body's time")
    p = sub.add_parser("pose", help="height Z (m) and tilt ROLL PITCH YAW (rad) of the body, standing up first if needed")
    for n in ("z", "roll", "pitch", "yaw"):
        p.add_argument(n.upper(), type=float)
    wt = sub.add_parser("watch", help="print the states, the events and the telemetry")
    wt.add_argument("--for", dest="seconds", type=float, metavar="SECONDS", help="stop after this many seconds of the body's time (default: until Ctrl-C)")
    wt.add_argument("--read-only", action="store_true", help="only read: do not take the command, do not keep the body company")
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    stop_emu = None
    try:
        if a.emu:
            url, stop_emu = start_emulator(a.speed, a.token or "emu", not a.no_floor)
        else:
            url = a.url or os.environ.get("BRODY_URL", DEFAULT_URL)
        token = a.token or os.environ.get("BRODY_TOKEN") or ("emu" if a.emu else "")
        state = {"every": a.telemetry_every, "last_tel": -10 ** 12}
        read_only = a.cmd == "watch" and a.read_only
        c = BodyClient(url, token, role="watch" if read_only else "command", on_message=lambda m: show(m, state))
        try:
            c.connect()
        except ProtocolError as e:
            print("brodyctl: the body refused the session: %s" % e, file=sys.stderr)
            return 3
        except OSError as e:
            print("brodyctl: cannot reach %s: %s" % (url, e), file=sys.stderr)
            return 3
        try:
            return run(c, a)
        finally:
            c.close()
    except KeyboardInterrupt:
        return 130
    except (ProtocolError, ConnectionError, TimeoutError) as e:
        print("brodyctl: %s" % e, file=sys.stderr)
        return 1
    finally:
        if stop_emu:
            stop_emu()


def run(c, a):
    if c.role != "command" and a.cmd != "watch":
        print("brodyctl: another client holds the command of this body: it may only be read", file=sys.stderr)
        return 3
    if a.cmd == "stand":
        ok = c.do_stand()
    elif a.cmd == "sit":
        ok = c.do_sit()
    elif a.cmd == "stop":
        ok = c.do_stop()
    elif a.cmd == "walk":
        ok = c.do_walk(a.VX, a.VY, a.WZ, a.seconds)
    elif a.cmd == "pose":
        ok = c.do_pose(a.Z, a.ROLL, a.PITCH, a.YAW)
    else:
        if a.seconds is None:
            for _ in c.messages(keep_alive=not a.read_only):
                pass
            return 1   # the body closed the connection
        c.run_for(a.seconds, keep_alive=not a.read_only)
        return 0
    print("brodyctl: %s: %s (state %s)" % (a.cmd, "done" if ok else "NOT done", c.state), flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
