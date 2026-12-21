#!/usr/bin/env python3
"""Tests the replay of a built site in a headless Chrome: python emu/site/test-replay.py SITE [--shots DIR] [--chrome PATH]

One line for each check, `ok` or `FAIL`; exits 0 if every check holds, 1 otherwise (and 1 if there is no Chrome).
For the walk run, in each of the four views and at three instants (the start, the middle, near the end):
- the position at which every foot is drawn is the one computed here, in Python, from trace.json, within one pixel,
  and the whole drawing (every attribute of every element) is the one that proj.py computes; the readings
  (state, command, load, temperature, buses, power) are the ones replay.py computes;
- a foot that touches is a disc and a foot in the air is a ring; every leg has its name; the far legs are thinner;
- the speeds 2x to 16x advance the clock exactly in proportion (the test feeds the frame times); the keyboard, the slider, the
  buttons and the events of the list land on the right time; the replay never starts by itself;
- the names of the legs (F1): in every view, at many instants, each name is inside the frame of its view and no two names touch;
  the caption of the view from above (F2) says what is fixed and what is up, and the projection does what it says, in both modes;
  the command in force reads as a sentence with units (F6), by the same words in Python and in the script; the table of the
  legs (F15) is no wider than its box, and does not scroll sideways, at 1400 and at 1024 px;
- the ground (task 2.20): for a run that has one (the fixture walk-ground and the runs of the scenarios on a ground of pieces),
  in each view and at several instants, every foot that touches is within 1.5 px of the ground drawn under it (the line or the
  tick of the side and front views, the band from above, the oblique view), the profile of the side and front views has the
  heights of `ground` at sampled points (read here from emu/ground.py), the script and proj.py draw the same, the labels of the
  pieces and the names of the legs do not meet, the events of the ground carry their mark in the list, on the time line and in the
  event of the moment; a run without a ground has no element of a ground, and no list of events shows the raw text of a command;
- the console has no error and no request failed or went to the network; with JavaScript off the page still shows
  the first instant (and the instant of the first failed check, for a failed run) and the tables.
With --shots DIR it also writes screenshots for the review. Standard library only.
"""
import argparse
import base64
import json
import math
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import proj  # noqa: E402
import replay  # noqa: E402
import runmodel  # noqa: E402

try:    # the independent oracle of the heights of a ground: the emulator's own (numpy), not the copy of the site
    _spec = __import__("importlib.util").util.spec_from_file_location("brody_ground", Path(__file__).resolve().parents[1] / "ground.py")
    _gmod = __import__("importlib.util").util.module_from_spec(_spec)
    _spec.loader.exec_module(_gmod)
except ImportError:      # pragma: no cover: no numpy, then the copy of the site judges (a weaker check)
    _gmod = None

FAILS = []
CHECKS = [0]


def check(ok, what, extra=""):
    CHECKS[0] += 1
    print("%s  %s%s" % ("ok  " if ok else "FAIL", what, ("  (%s)" % extra) if extra else ""))
    if not ok:
        FAILS.append(what)
    sys.stdout.flush()
    return ok


# ---------------------------------------------------------------- a minimal DevTools client (from bro's test)

class WS:
    """Just enough of a WebSocket client to talk to the DevTools protocol."""

    def __init__(self, url):
        rest = url.split("://", 1)[1]
        hostport, path = rest.split("/", 1)
        host, port = hostport.split(":")
        self.s = socket.create_connection((host, int(port)), timeout=30)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall(("GET /%s HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                        "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n" % (path, hostport, key)).encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            buf += self.s.recv(1)
        if b" 101 " not in buf.split(b"\r\n")[0]:
            raise RuntimeError("handshake refused: %r" % buf[:80])

    def send(self, text):
        data = text.encode()
        n = len(data)
        head = bytes([0x81])
        if n < 126:
            head += bytes([0x80 | n])
        elif n < 65536:
            head += bytes([0x80 | 126]) + struct.pack(">H", n)
        else:
            head += bytes([0x80 | 127]) + struct.pack(">Q", n)
        mask = os.urandom(4)
        self.s.sendall(head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))

    def _read(self, n):
        buf = b""
        while len(buf) < n:
            c = self.s.recv(n - len(buf))
            if not c:
                raise ConnectionError("connection closed")
            buf += c
        return buf

    def recv(self):
        msg = b""
        while True:
            b0, b1 = self._read(2)
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack(">H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._read(8))[0]
            payload = self._read(n)
            op = b0 & 0x0F
            if op == 8:
                raise ConnectionError("closed by the browser")
            if op == 9:
                continue
            msg += payload
            if b0 & 0x80:
                return msg.decode("utf-8", "replace")




class Browser:
    # How long one start of the browser may take. A cold CI runner may need more than ten seconds.
    START_WAIT_S = 60.0
    STARTS = 2

    def __init__(self, chrome):
        self.tmp = None
        self.proc = None
        self.err = None
        url, why = None, []
        for n in range(self.STARTS):
            url, said = self._start(chrome)
            if url:
                break
            why.append("start %d: %s" % (n + 1, said))
            self._stop()
        if not url:
            raise RuntimeError("the browser does not answer after %d starts (each may take %.0f s); %s"
                               % (self.STARTS, self.START_WAIT_S, "; ".join(why)))
        self.ws = WS(url)
        self.n = 0
        self.problems = []
        self.requests = []
        for m in ("Runtime.enable", "Log.enable", "Page.enable", "Network.enable"):
            self.call(m)

    def _note(self, msg):
        m = msg.get("method")
        p = msg.get("params", {})
        if m == "Runtime.consoleAPICalled" and p.get("type") in ("error", "assert"):
            self.problems.append("console.%s: %s" % (p["type"], " ".join(str(a.get("value", a.get("description", ""))) for a in p.get("args", []))))
        elif m == "Runtime.exceptionThrown":
            d = p.get("exceptionDetails", {})
            self.problems.append("exception: %s" % (d.get("exception", {}).get("description") or d.get("text")))
        elif m == "Log.entryAdded" and p.get("entry", {}).get("level") == "error":
            self.problems.append("log: %s %s" % (p["entry"].get("text"), p["entry"].get("url", "")))
        elif m == "Network.loadingFailed" and not p.get("canceled"):
            self.problems.append("request failed: %s" % p.get("errorText"))
        elif m == "Network.requestWillBeSent":
            url = p.get("request", {}).get("url", "")
            self.requests.append(url)
            if not url.startswith(("http://127.0.0.1:", "file://", "data:")):
                self.problems.append("request to the outside: %s" % url[:100])

    def call(self, method, **params):
        self.n += 1
        i = self.n
        self.ws.send(json.dumps({"id": i, "method": method, "params": params}))
        while True:
            msg = json.loads(self.ws.recv())
            if msg.get("id") == i:
                if "error" in msg:
                    raise RuntimeError("%s: %s" % (method, msg["error"]))
                return msg.get("result", {})
            self._note(msg)

    def drain(self, secs=0.0):
        """Read pending events for a while."""
        end = time.time() + secs
        self.ws.s.settimeout(0.05)
        try:
            while True:
                try:
                    self._note(json.loads(self.ws.recv()))
                except (socket.timeout, TimeoutError):
                    if time.time() >= end:
                        break
        finally:
            self.ws.s.settimeout(60)

    def eval(self, expr, wait=False):
        r = self.call("Runtime.evaluate", expression=expr, returnByValue=True, awaitPromise=wait)
        if "exceptionDetails" in r:
            raise RuntimeError("js: %s" % r["exceptionDetails"].get("exception", {}).get("description"))
        return r["result"].get("value")

    def goto(self, url, ready="window.brodyReplay"):
        self.call("Page.navigate", url=url)
        for _ in range(100):
            time.sleep(0.1)
            self.drain(0)
            if self.eval("document.readyState") == "complete" and (not ready or self.eval("!!(%s)" % ready)):
                break
        self.drain(0.3)

    def key(self, key, code=None, shift=False):
        for typ in ("keyDown", "keyUp"):
            self.call("Input.dispatchKeyEvent", type=typ, key=key, code=code or key, modifiers=8 if shift else 0,
                      text=key if typ == "keyDown" and len(key) == 1 else "")

    def media(self, **features):
        self.call("Emulation.setEmulatedMedia", features=[{"name": k, "value": v} for k, v in features.items()])

    def shot(self, path, selector):
        rect = self.eval("(function(){var r=document.querySelector(%s).getBoundingClientRect();"
                         "return {x:r.left+scrollX,y:r.top+scrollY,width:r.width,height:r.height};})()" % json.dumps(selector))
        r = self.call("Page.captureScreenshot", format="png", captureBeyondViewport=True,
                      clip=dict(rect, scale=1))
        with open(path, "wb") as f:
            f.write(base64.b64decode(r["data"]))

    def _start(self, chrome):
        """Starts the browser and waits for its page. Returns (url, None), or (None, what went wrong)."""
        self.tmp = tempfile.mkdtemp(prefix="brody-chrome-")
        self.err = tempfile.TemporaryFile()
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        try:
            self.proc = subprocess.Popen(
                [chrome, "--headless=new", "--no-sandbox", "--disable-gpu", "--hide-scrollbars", "--mute-audio",
                 "--autoplay-policy=no-user-gesture-required", "--no-first-run", "--disable-extensions",
                 "--user-data-dir=" + self.tmp, "--remote-debugging-port=%d" % port, "--window-size=1200,1300", "about:blank"],
                stdout=subprocess.DEVNULL, stderr=self.err)
        except OSError as e:
            return None, "it could not be started: %s" % e
        end = time.monotonic() + self.START_WAIT_S
        while time.monotonic() < end:
            try:
                with urllib.request.urlopen("http://127.0.0.1:%d/json/list" % port, timeout=2) as r:
                    pages = [p for p in json.load(r) if p.get("type") == "page"]
                if pages:
                    return pages[0]["webSocketDebuggerUrl"], None
            except (OSError, ValueError):
                pass
            if self.proc.poll() is not None:
                return None, "it exited with code %s; it wrote: %s" % (self.proc.returncode, self._said())
            time.sleep(0.1)
        return None, "no page in %.0f s; it wrote: %s" % (self.START_WAIT_S, self._said())

    def _said(self):
        """The end of what the browser wrote on its error output, on one line."""
        try:
            self.err.seek(0)
            text = self.err.read()[-600:].decode("utf-8", "replace")
        except (OSError, ValueError):
            return "(not readable)"
        return " | ".join(l.strip() for l in text.splitlines() if l.strip()) or "(nothing)"

    def _stop(self):
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(10)
            except Exception:
                self.proc.kill()
                try:
                    self.proc.wait(10)
                except Exception:
                    pass
            self.proc = None
        if self.err is not None:
            self.err.close()
            self.err = None
        if self.tmp:
            shutil.rmtree(self.tmp, ignore_errors=True)
            self.tmp = None

    def close(self):
        self._stop()




def find_chrome(arg):
    if arg:  # an explicit --chrome is never replaced by another browser
        return shutil.which(arg)
    for c in [arg, os.environ.get("CHROME"), "google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "chrome"]:
        if c and shutil.which(c):
            return shutil.which(c)
    return None


class Quiet(SimpleHTTPRequestHandler):
    def log_message(self, *a):
        pass


def serve(site):
    h = lambda *a, **k: Quiet(*a, directory=site, **k)  # noqa: E731
    srv = ThreadingHTTPServer(("127.0.0.1", 0), h)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv




# ---------------------------------------------------------------- the tests

def js_str(s):
    return json.dumps(s)


def numeric_close(a, b, tol=0.11):
    """Two attribute texts are the same up to the rounding of their numbers."""
    pa, pb = re.split(r"(-?\d+\.?\d*)", a), re.split(r"(-?\d+\.?\d*)", b)
    if len(pa) != len(pb):
        return False
    for i, (x, y) in enumerate(zip(pa, pb)):
        if i % 2 == 0:
            if x != y:
                return False
        elif abs(float(x) - float(y)) > tol:
            return False
    return True


def load(site, rid):
    return runmodel.Run(Path(site) / "runs" / rid)


def foot_pixels(br, view, names):
    """The centre of every foot, in pixels of the page, and the scale of the drawing in pixels for one unit of the svg."""
    return br.eval("""(function(){var svg=document.querySelector('svg[data-view=%s]'), r=svg.getBoundingClientRect(), o={};
      %s.forEach(function(n){var b=svg.querySelector('[data-e="foot-'+n+'"]').getBoundingClientRect();
        o[n]=[b.left+b.width/2,b.top+b.height/2];});
      return {k:r.width/%d,x:r.left,y:r.top,feet:o};})()""" % (js_str(view), json.dumps(names), proj.W))


def spread(D, n):
    """n instants from the start to the end of a run, on the grid of the frames (20 a second)."""
    return [round(D * k / (n - 1) * 20) / 20 for k in range(n)]


def label_tests(br, rid, D, n=9):
    """F1: in each view, at n instants, the box of every name of a leg is inside the box of the view and no two boxes meet."""
    for view in proj.VIEWS:
        modes = ("follow", "room") if view == "top" else ("follow",)
        bad, seen = [], 0
        for mode in modes:
            for t in spread(D, n):
                br.eval("brodyReplay.setMode(%s); brodyReplay.seek(%r)" % (js_str(mode), t))
                got = br.eval("""(function(){var svg=document.querySelector('svg[data-view=%s]'),f=svg.getBoundingClientRect(),o=[];
                  Array.prototype.forEach.call(svg.querySelectorAll('[data-e^="lab-"]'),function(e){
                    if(e.getAttribute('display')==='none'||!e.textContent)return;var b=e.getBoundingClientRect();
                    o.push([e.textContent,b.left-f.left,b.top-f.top,b.right-f.left,b.bottom-f.top]);});
                  return {f:[f.width,f.height],l:o};})()""" % js_str(view))
                k = got["f"][0] / proj.W
                for tx, l, tp, r_, bt in got["l"]:
                    seen += 1
                    if l < -0.5 or tp < -0.5 or r_ > got["f"][0] + 0.5 or bt > got["f"][1] + 0.5:
                        bad.append("%s at %.2f s cut (%.0f,%.0f,%.0f,%.0f of %.0f x %.0f)" % (tx, t, l / k, tp / k, r_ / k, bt / k, proj.W, proj.H))
                for a in range(len(got["l"])):
                    for b in range(a + 1, len(got["l"])):
                        A, B = got["l"][a], got["l"][b]
                        if min(A[3], B[3]) - max(A[1], B[1]) > 0.5 and min(A[4], B[4]) - max(A[2], B[2]) > 0.5:
                            bad.append("%s and %s at %.2f s meet" % (A[0], B[0], t))
        check(seen > 0 and not bad, "[%s] view %s: every name of a leg is inside the frame and none meets another (%d instants)" % (rid, view, n),
              "; ".join(bad[:3]) if bad or seen else "no name found")


def caption_tests(br, rid, D):
    """F2: the caption of the view from above says what is fixed and what is up, and the drawing does what it says."""
    cap = br.eval("(function(){var s=document.querySelector('svg[data-view=top]');return s.closest('figure').querySelector('figcaption').textContent;})()")
    want = proj.TITLES["top"] + " " + proj.SUBS["top"]
    check(cap.replace("\n", " ").strip() == want and "forward" not in cap and "room" in cap and "x axis is up" in cap,
          "[%s] the caption of the view from above says that the room is fixed and its x axis is up" % rid, cap)
    worst = 0.0
    for mode in ("follow", "room"):
        for t in spread(D, 4):
            o, px, py = (br.eval("brodyReplay.project('top', %r, %s, %s)" % (t, js_str(mode), json.dumps(p))) for p in ((0, 0, 0), (1000, 0, 0), (0, 1000, 0)))
            # the room's x axis goes up the page (the row falls, the column stays), its y axis goes left (the column falls)
            worst = max(worst, abs(px[0] - o[0]), abs(py[1] - o[1]))
            if not (px[1] < o[1] - 1 and py[0] < o[0] - 1):
                worst = 1e9
    check(worst < 1e-6, "[%s] the view from above keeps the axes of the room at every instant, in both modes (what the caption says)" % rid,
          "off by %g" % worst)


COMMANDS = [("stand", "stand up"), ("sit", "sit down"), ("stop", "stop"), ("hello", "open the session"),
            ("twist vx_m_s 0.072", "walk forward at 72 mm/s"),
            ("twist vx_m_s -0.05, vy_m_s 0, wz_rad_s 0", "walk backward at 50 mm/s"),
            ("twist vx_m_s 0, vy_m_s 0.03, wz_rad_s 0", "step left at 30 mm/s"),
            ("twist vx_m_s 0, vy_m_s -0.03", "step right at 30 mm/s"),
            ("twist vx_m_s 0, vy_m_s 0, wz_rad_s 0.3491", "turn left at 20\u00b0/s"),
            ("twist vx_m_s 0.05, wz_rad_s -0.1745", "walk forward at 50 mm/s and turn right at 10\u00b0/s"),
            ("twist vx_m_s 0.05, vy_m_s 0.02, wz_rad_s 0.1745", "walk forward at 50 mm/s, step left at 20 mm/s and turn left at 10\u00b0/s"),
            ("twist vx_m_s 0, vy_m_s 0, wz_rad_s 0", "stand still, no motion asked"),
            ("pose z_m 0.12, roll_rad 0.0873, pitch_rad -0.0524, yaw_rad 0", "hold the body at height 120 mm, roll 5\u00b0, pitch -3\u00b0 and yaw 0\u00b0"),
            ("pose z_m 0.1", "hold the body at height 100 mm"),
            ("stand (not taken)", "stand up (not taken)"),
            ("twist vx_m_s 0.05 (not taken)", "walk forward at 50 mm/s (not taken)"),
            ("jump", "jump"), ("twist speed 3", "twist speed 3"), ("stand now", "stand now"), ("twist vx_m_s fast", "twist vx_m_s fast")]


def command_tests(br, base, site, rid, fixture):
    """F6: the formatter gives the sentences above (in Python and in the script), and the page of the run says them."""
    bad = [(raw, replay.command_words(raw)) for raw, want in COMMANDS if replay.command_words(raw) != want]
    check(not bad, "the command is written as a sentence with units, every kind of command, the unknown ones as they are (Python)", str(bad[:2]))
    br.goto(base + "run/%s.html" % rid)
    got = [(raw, br.eval("brodyReplay.words(%s)" % js_str(raw))) for raw, _ in COMMANDS]
    bad = [(raw, g) for (raw, want), (_, g) in zip(COMMANDS, got) if g != want]
    check(not bad, "the script writes the same sentences", str(bad[:2]))
    r = load(site, rid)
    cmds = [(e["t"], e["what"][len("command:"):].strip()) for e in r.run["timeline"] if e["what"].startswith("command:")]
    seen, bad = [], []
    for k, (t, raw) in enumerate(cmds):
        if k + 1 < len(cmds) and cmds[k + 1][0] <= t + 1e-9:
            continue            # another command at the same instant is the one in force
        br.eval("brodyReplay.seek(%r)" % t)
        text = br.eval("document.querySelector('[data-r=command]').textContent")
        seen.append(text)
        if text != replay.command_words(raw) or re.search(r"_m_s|_rad|twist|pose", text):
            bad.append((raw, text))
    check(cmds and not bad, "[%s] the page says each command in force as a sentence (%s)" % (rid, "; ".join(seen[:4])), str(bad[:2]))
    if fixture:
        # the fixture says "walk 100 mm/s", which is no kind of message: it stays as it is, as an unknown kind does
        check(seen == ["stand up", "walk 100 mm/s", "sit down"],
              "[%s] the page of the fixture run reads 'stand up', 'walk 100 mm/s' (an unknown kind, as it is), 'sit down'" % rid, str(seen))
    return seen


def table_tests(br, base, rid, widths=(1400, 1024)):
    """F15: the table of the legs is no wider than its box and nothing scrolls sideways."""
    for w in widths:
        br.call("Emulation.setDeviceMetricsOverride", width=w, height=900, deviceScaleFactor=1, mobile=False)
        br.goto(base + "run/%s.html" % rid)
        br.eval("brodyReplay.seek(brodyReplay.duration / 2)")
        got = br.eval("""(function(){var t=document.querySelector('table.servos'),b=t.closest('.tw'),tr=t.getBoundingClientRect(),br=b.getBoundingClientRect(),
          cut=Array.prototype.filter.call(t.querySelectorAll('th,td'),function(c){return c.getBoundingClientRect().right>br.right+0.5;}).length;
          return {t:tr.width,b:b.clientWidth,sw:b.scrollWidth,cut:cut,page:document.documentElement.scrollWidth-document.documentElement.clientWidth};})()""")
        check(got["t"] <= got["b"] + 0.5 and got["sw"] <= got["b"] + 0.5 and got["cut"] == 0 and got["page"] <= 1,
              "[%s] at %d px the table of the legs is no wider than its box, no column is cut and nothing scrolls sideways" % (rid, w),
              "table %.0f px in a box of %d px (content %d), %d cells cut, page +%d" % (got["t"], got["b"], got["sw"], got["cut"], got["page"]))
    br.call("Emulation.setDeviceMetricsOverride", width=1400, height=1000, deviceScaleFactor=1, mobile=False)


def replay_tests(br, base, site, rid, person=True):
    r = load(site, rid)
    frames = r.frames()
    names = r.trace["legs"]
    room = proj.room_fit(frames)
    D = r.duration
    instants = [0.0, round(D / 2 * 20) / 20, round((D - 0.5) * 20) / 20]
    mount = {l["name"]: l["mount"] for l in r.run["robot"]["legs"]}
    far = replay.far_of(mount)
    ground = proj.ground_pieces(r.run["ground"]) if r.has_ground else None
    br.call("Emulation.setDeviceMetricsOverride", width=1400, height=1000, deviceScaleFactor=1, mobile=False)
    br.goto(base + "run/%s.html" % rid)
    check(br.eval("brodyReplay.playing() === false && brodyReplay.time() === 0"), "the replay is paused at 0 s on load")
    time.sleep(1.2)
    check(br.eval("brodyReplay.playing() === false && brodyReplay.time() === 0"), "the replay does not start by itself (1.2 s later)")
    for view in proj.VIEWS:
        for mode in (("follow", "room") if view == "top" else ("follow",)):
            for t in instants:
                br.eval("brodyReplay.setMode(%s); brodyReplay.seek(%r)" % (js_str(mode), t))
                i = r.frame_index(t)
                F = frames[i]
                v = proj.View(view, F, mode, room)
                got = foot_pixels(br, view, names)
                worst, who = 0.0, ""
                for k, nm in enumerate(names):
                    ux, uy = v.xy(F["legs"][k][3])
                    ex, ey = got["x"] + ux * got["k"], got["y"] + uy * got["k"]
                    d = math.hypot(got["feet"][nm][0] - ex, got["feet"][nm][1] - ey)
                    if d > worst:
                        worst, who = d, nm
                tag = "view %s%s at %.2f s" % (view, "" if view != "top" else " (%s)" % mode, t)
                check(worst <= 1.0, "%s: every foot is drawn where trace.json puts it" % tag,
                      "worst %s off by %.2f px" % (who, worst))
                # the touching feet are discs, the others rings
                st = br.eval("""(function(){var svg=document.querySelector('svg[data-view=%s]'),o={};
                  %s.forEach(function(n){var e=svg.querySelector('[data-e="foot-'+n+'"]'),c=getComputedStyle(e);
                  o[n]=[e.getAttribute('data-touch'),c.fill,c.stroke];});return o;})()""" % (js_str(view), json.dumps(names)))
                sensed_run = F.get("sensed") is not None   # then the fill is the pressure as sensed: senses_tests judges it
                bad = [nm for k, nm in enumerate(names)
                       if (st[nm][0] != ("1" if F["touch"][k] else "0")) or (not sensed_run and (st[nm][1] == st[nm][2]) != bool(F["touch"][k]))]
                check(not bad, "%s: touching feet are full discs, feet in the air are rings" % tag, "wrong: %s" % bad)
                # the whole drawing equals the Python one
                trail = [(f["pos"][0], f["pos"][1]) for f in frames[:i + 1:2]]
                want = proj.scene(view, F, mode, room, trail, names, ground)
                have = br.eval("brodyReplay.scene(%s, %r, %s)" % (js_str(view), t, js_str(mode)))
                diffs = [k for k in want if k not in have or any(a not in have[k] or not numeric_close(str(want[k][a]), str(have[k][a])) for a in want[k])]
                check(not diffs, "%s: the script computes the drawing that proj.py computes" % tag, "differs: %s" % diffs[:4])
                # what is in the page is what the script computed (the set attributes), for the elements of the legs
                dom = br.eval("""(function(){var svg=document.querySelector('svg[data-view=%s]'),o={};
                  Array.prototype.forEach.call(svg.querySelectorAll('[data-e]'),function(e){var a={};
                  Array.prototype.forEach.call(e.attributes,function(x){a[x.name]=x.value;});a['#text']=e.textContent;o[e.getAttribute('data-e')]=a;});return o;})()""" % js_str(view))
                miss = [k for k in want if k not in ("scale",) and any(a != "#text" and (k not in dom or a not in dom[k] or not numeric_close(str(want[k][a]), dom[k][a])) for a in want[k])]
                check(not miss, "%s: the page holds the elements and attributes of the drawing" % tag, "wrong: %s" % miss[:4])
    # points: the two projections agree on arbitrary points
    worst = 0.0
    for view in proj.VIEWS:
        for t in instants:
            F = frames[r.frame_index(t)]
            for p in ((0, 0, 0), (123.4, -56.7, 80.0), (-300.0, 250.0, 15.5), (F["pos"][0] + 10, F["pos"][1] - 20, 33.0)):
                ex = proj.View(view, F, "follow", room).xy(p)
                gx = br.eval("brodyReplay.project(%s, %r, 'follow', %s)" % (js_str(view), t, json.dumps(list(p))))
                worst = max(worst, abs(ex[0] - gx[0]), abs(ex[1] - gx[1]))
    check(worst < 1e-6, "projection: Python and JavaScript agree on arbitrary points in the four views", "worst %.2e px" % worst)
    # names, far legs, floor line, scale bar, polygon, person
    for view in proj.VIEWS:
        br.eval("brodyReplay.setMode('follow'); brodyReplay.seek(%r)" % instants[1])
        info = br.eval("""(function(){var svg=document.querySelector('svg[data-view=%s]'),names=[];
          Array.prototype.forEach.call(svg.querySelectorAll('[data-e^="lab-"]'),function(e){if(e.getAttribute('display')!=='none')
            e.textContent.split(' ').forEach(function(n){names.push(n);});});
          var w=function(sel){var e=svg.querySelector(sel);return e?parseFloat(getComputedStyle(e).strokeWidth):null;};
          return {names:names.sort(),floor:!!svg.querySelector('.floor'),scale:!!svg.querySelector('[data-e=scale-bar]')&&svg.querySelector('[data-e=scale]').textContent,
            near:w('.leg:not(.far)'),far:w('.leg.far'),support:!!svg.querySelector('[data-e=support]'),person:!!svg.querySelector('[data-e=p-ring-0]')};})()""" % js_str(view))
        check(info["names"] == sorted(names), "view %s: every leg has its name (L1 to L4, R1 to R4)" % view, str(info["names"]))
        check(bool(info["scale"]), "view %s: a scale bar with its length" % view, str(info["scale"]))
        if view in ("side", "front"):
            check(info["floor"], "view %s: the floor line" % view)
        if view != "top":
            check(info["far"] is not None and info["near"] is not None and info["far"] < info["near"],
                  "view %s: the legs of the far side are thinner" % view, "%s against %s" % (info["far"], info["near"]))
        else:
            check(info["support"] and (info["person"] or not person), "view top: the polygon, the centre of mass and the person's circle are there")
    # the person: at an instant with a person present, the circle is drawn and has the radius of 0.8 m
    tp = next((k * 0.05 for k, F in enumerate(frames) if F["people"] and F["people"][0][0]), None)
    if tp is not None:
        br.eval("brodyReplay.setMode('follow'); brodyReplay.seek(%r)" % tp)
        p = br.eval("""(function(){var svg=document.querySelector('svg[data-view=top]'),e=svg.querySelector('[data-e=p-ring-0]'),
          b=e.getBoundingClientRect();return [b.width/(svg.getBoundingClientRect().width/%d)/2, e.getAttribute('display')];})()""" % proj.W)
        check(abs(p[0] - 800 * proj.TOP_S) < 1.5 and p[1] == "inline", "view top: a person in the room has a circle of 0.8 m (%.1f px for %.1f)" % (p[0], 800 * proj.TOP_S))
    elif person:
        check(False, "the run has a person in some frame")
    # readings
    worst = []
    for t in instants:
        br.eval("brodyReplay.seek(%r)" % t)
        want_t, want_w = replay.readings(r, t)
        have = br.eval("brodyReplay.readings(%r)" % t)
        dom = br.eval("""(function(){var o={};Array.prototype.forEach.call(document.querySelectorAll('[data-replay] [data-r]'),
          function(e){o[e.getAttribute('data-r')]=e.textContent;});return o;})()""")
        for k, v in want_t.items():
            if have["tx"].get(k) != v:
                worst.append("%s@%s: %r against %r" % (k, t, have["tx"].get(k), v))
            if k not in ("event",) and dom.get(k) != v and k != "time":
                worst.append("page %s@%s: %r against %r" % (k, t, dom.get(k), v))
            if k == "time" and dom.get(k) != v:
                worst.append("page time@%s" % t)
        for k, v in want_w.items():
            if have["wd"].get(k) != v:
                worst.append("width %s@%s" % (k, t))
    check(not worst, "the readings (state, command, load, temperature, buses, voltage, power, feet) are the ones replay.py computes",
          "; ".join(worst[:3]))
    # the first instant of the page as the generator drew it equals the script's first draw (a page without the redraw)
    # clock: speeds
    # The page's own clock arithmetic is driven with frame times the test supplies (a stubbed requestAnimationFrame and
    # performance.now), so the result does not depend on how busy the machine is: 10 frames of `step` ms of wall time must
    # advance the clock by exactly 10 x step x the speed. The step is kept small enough that 16x stays inside the run
    # (the replay stops at the end of the run: a run shorter than 16 s would otherwise cap the rate), and below the
    # 0.5 s the replay allows a frame.
    br.eval("""(function(){var w=window;w.__raf=window.requestAnimationFrame;w.__pn=performance.now;w.__cb=null;w.__now=1000;
      window.requestAnimationFrame=function(cb){w.__cb=cb;return 1;};performance.now=function(){return w.__now;};
      w.__drive=function(n,step){for(var i=0;i<n;i++){w.__now+=step;var cb=w.__cb;w.__cb=null;if(cb)cb(w.__now);}};})()""")
    try:
        step = min(100.0, r.duration * 1000.0 / (16 * 10 * 2))
        rates = {}
        for sp in (1, 2, 4, 8, 16):
            br.eval("brodyReplay.pause(); brodyReplay.seek(0); brodyReplay.setSpeed(%d); brodyReplay.play(); window.__drive(10, %r); brodyReplay.pause()" % (sp, step))
            rates[sp] = br.eval("brodyReplay.time()") / (10 * step / 1000.0)
    finally:
        br.eval("window.requestAnimationFrame=window.__raf;performance.now=window.__pn")
    check(abs(rates[1] - 1) < 1e-6, "speed 1x advances the clock at one second a second (frame times fed by the test)", "%.6f" % rates[1])
    for sp in (2, 4, 8, 16):
        check(abs(rates[sp] - sp) < 1e-6, "speed %dx advances the clock %d times as fast as 1x (frame times fed by the test; clock rate %.4f)" % (sp, sp, rates[sp]),
              "ratio %.6f" % (rates[sp] / sp))
    # with the real frames the clock runs at all (no rate is asserted: it depends on the machine)
    br.eval("brodyReplay.seek(0); brodyReplay.setSpeed(1)")
    adv = br.eval("new Promise(function(ok){brodyReplay.play();setTimeout(function(){brodyReplay.pause();ok(brodyReplay.time());},1000);})", wait=True)
    check(adv > 0, "with the browser's own frames the clock advances", "%.3f s" % adv)
    br.eval("brodyReplay.setSpeed(1); brodyReplay.pause(); brodyReplay.seek(0)")
    # keyboard
    br.eval("document.activeElement && document.activeElement.blur(); brodyReplay.seek(10)")
    br.key(" ", "Space")
    check(br.eval("brodyReplay.playing()"), "keyboard: space plays")
    br.key(" ", "Space")
    check(not br.eval("brodyReplay.playing()"), "keyboard: space pauses")
    t0 = br.eval("brodyReplay.time()")
    br.key("ArrowRight")
    check(abs(br.eval("brodyReplay.time()") - (t0 + 5)) < 1e-6, "keyboard: right arrow goes 5 s on")
    br.key("ArrowLeft")
    check(abs(br.eval("brodyReplay.time()") - t0) < 1e-6, "keyboard: left arrow goes 5 s back")
    evs = sorted({e["t"] for e in r.run["timeline"]})
    nxt = min((e for e in evs if e > t0 + 1e-6), default=None)
    br.key("ArrowRight", shift=True)
    check(nxt is not None and abs(br.eval("brodyReplay.time()") - nxt) < 1e-6, "keyboard: shift + right arrow goes to the next event (%s s)" % nxt)
    prv = max((e for e in evs if e < nxt - 1e-6), default=None)
    br.key("ArrowLeft", shift=True)
    check(prv is not None and abs(br.eval("brodyReplay.time()") - prv) < 1e-6, "keyboard: shift + left arrow goes to the previous event (%s s)" % prv)
    br.key("3")
    check(br.eval("brodyReplay.speed()") == 4, "keyboard: 3 sets the speed 4x")
    br.key("1")
    br.key("f")
    check(br.eval("brodyReplay.mode()") == "room", "keyboard: f switches the view from above to stay with the room")
    br.key("f")
    check(br.eval("brodyReplay.mode()") == "follow", "keyboard: f switches it back to follow the body")
    br.key("End")
    check(abs(br.eval("brodyReplay.time()") - D) < 1e-6, "keyboard: End goes to the end")
    br.key("Home")
    check(br.eval("brodyReplay.time()") == 0, "keyboard: Home goes to the start")
    # slider, buttons, events
    br.eval("var s=document.querySelector('[data-seek]');s.value=13.45;s.dispatchEvent(new Event('input',{bubbles:true}))")
    check(abs(br.eval("brodyReplay.time()") - 13.45) < 1e-6, "the slider lands on the time it shows (13.45 s)")
    check(br.eval("document.querySelector('[data-clock]').textContent").startswith("13.45"), "the clock shows the time of the slider")
    lis = br.eval("Array.prototype.map.call(document.querySelectorAll('[data-ev] li'),function(l){return +l.getAttribute('data-t');})")
    check(len(lis) == len(r.run["timeline"]) and len(lis) > 0, "the list holds every event of the run (%d)" % len(lis))
    ok = True
    for k in (0, len(lis) // 2, len(lis) - 1):
        br.eval("document.querySelectorAll('[data-ev] li')[%d].click()" % k)
        ok = ok and abs(br.eval("brodyReplay.time()") - lis[k]) < 1e-6
    check(ok, "a click on an event of the list jumps to its time")
    cur = br.eval("var c=document.querySelector('[data-ev] li[aria-current]');c&&c.textContent")
    check(bool(cur) and r.run["timeline"][-1]["what"] in cur, "the event of the moment is marked in the list")
    br.eval("brodyReplay.seek(10)")
    br.eval("document.querySelector('[data-next]').click()")
    nxt = min(e for e in evs if e > 10 + 1e-6)
    check(abs(br.eval("brodyReplay.time()") - nxt) < 1e-6, "the button 'event >' goes to the next event")
    br.eval("document.querySelector('[data-prev]').click()")
    check(abs(br.eval("brodyReplay.time()") - max(e for e in evs if e < nxt - 1e-6)) < 1e-6, "the button '< event' goes to the previous event")
    br.eval("document.querySelector('[data-play]').click()")
    check(br.eval("brodyReplay.playing()"), "the button Play plays")
    br.eval("document.querySelector('[data-play]').click()")
    check(not br.eval("brodyReplay.playing()"), "the button Pause pauses")
    br.eval("brodyReplay.pause()")
    # the charts' cursor follows the clock
    br.eval("brodyReplay.seek(%r)" % (D / 2))
    cur = br.eval("(function(){var c=document.querySelector('[data-cursor]');return c&&[+c.getAttribute('x1'),+c.getAttribute('data-x0'),+c.getAttribute('data-x1')];})()")
    check(cur is not None and abs(cur[0] - (cur[1] + (cur[2] - cur[1]) / 2)) < 0.2, "the cursor of the charts follows the clock")
    br.drain(0.2)
    check(not br.problems, "the console has no error, no failed request and nothing went to the network", "; ".join(br.problems[:3]))
    outside = [u for u in br.requests if not u.startswith(("http://127.0.0.1:", "file://", "data:"))]
    check(not outside, "no request left the machine (%d requests, all to the local folder)" % len(br.requests), str(outside[:2]))


def nojs_tests(br, base, site, rid, failed):
    r = load(site, rid)
    br.call("Emulation.setScriptExecutionDisabled", value=True)
    try:
        br.goto(base + "run/%s.html" % rid, ready=None)
        info = br.eval("""(function(){return {views:document.querySelectorAll('[data-views] svg[data-view]').length,
          feet:document.querySelectorAll('[data-views] svg[data-view=top] .foot').length,
          checks:document.querySelectorAll('table tbody tr').length,
          servos:document.querySelectorAll('table.servos tbody tr').length,
          state:(document.querySelector('[data-r=state]')||{}).textContent,
          bar:(document.querySelector('[data-bar]')||{hidden:null}).hidden,
          fail:document.querySelectorAll('.rp-fail svg[data-view]').length,
          failh:(document.querySelector('.rp-fail h3')||{}).textContent,
          ev:document.querySelectorAll('[data-ev] li').length,
          charts:document.querySelectorAll('.chartsvg').length};})()""")
        txt, _ = replay.readings(r, 0.0)
        check(info["views"] == 4 and info["feet"] == 8, "[%s] without JavaScript: the four views of the first instant are there, with their 8 feet" % rid)
        check(info["checks"] >= len(r.run["checks"]) + 8 and info["servos"] == 8 and info["state"] == txt["state"],
              "[%s] without JavaScript: the tables and the readings of the first instant are there (state: %s)" % (rid, info["state"]))
        check(info["bar"] is True and info["ev"] == len(r.run["timeline"]) and info["charts"] > 0,
              "[%s] without JavaScript: the controls stay hidden, the events and the charts are there" % rid)
        ft = r.first_failure_time()
        if failed:
            check(ft is not None and info["fail"] == 4 and ft is not None and ("%.2f s" % ft) in (info["failh"] or ""),
                  "[%s] without JavaScript: the instant of the first failed check (%s s) is drawn too" % (rid, ft))
        else:
            check(info["fail"] == 0, "[%s] without JavaScript: no extra instant for a run that did not fail" % rid)
    finally:
        br.call("Emulation.setScriptExecutionDisabled", value=False)


# ---------------------------------------------------------------- the ground (task 2.20, part b)

RAW_COMMAND = re.compile(r"_m_s|_rad|\btwist\b|\bpose\b")
GROUND_SAMPLES = (
    "a foot touches early: L2, on ground 15.0 mm high, 3.8 mm above the depth of its stance",
    "a foot hits a side face: L2 crosses it 9.4 mm below its top, and is not stopped",
    "a foot finds nothing: L2 is at the depth of its stance and 8.2 mm above the ground",
    "the body tilts beyond 5 degrees: 7.3",
    "the centre of mass leaves the support: 4.2 mm outside")
NOT_GROUND = ("a foot slips: L2", "the body tips", "state: walking", "command: stand", "a person enters the room", "the belly touches")


def height_oracle(r):
    """The height of the ground at x (mm), from the emulator's own ground.py if there is numpy, else from the site's copy."""
    if _gmod is not None:
        g = _gmod.Ground.from_description(r.run["ground"]["pieces"])
        return lambda x: float(g.height(x))
    P = proj.ground_pieces(r.run["ground"])
    return lambda x: proj.ground_h(P, x)


def interp(points, px):
    """The y of a polyline [(x, y)] at x = px (None at a vertical jump or outside)."""
    for (xa, ya), (xb, yb) in zip(points, points[1:]):
        if xb - xa > 1e-6 and xa - 1e-6 <= px <= xb + 1e-6:
            return ya + (yb - ya) * (px - xa) / (xb - xa)
    return None


def parse_points(text):
    return [tuple(float(c) for c in p.split(",")) for p in text.split()]


def event_tests(br, base, site, rid):
    """The events of the run: the list, the time line and the event of the moment tell the events of the ground apart; the
    commands are sentences, not the text of the message (F23)."""
    r = load(site, rid)
    br.goto(base + "run/%s.html" % rid)
    tl = r.run["timeline"]
    gnd = [e for e in tl if replay.is_ground_event(e["what"])]
    info = br.eval("""(function(){var lis=Array.prototype.slice.call(document.querySelectorAll('[data-ev] li')),o=[];
      lis.forEach(function(li){var m=li.querySelector('.gmark');o.push([li.className,!!m,m?m.textContent:'',li.textContent]);});
      return {lis:o,tri:document.querySelectorAll('svg.tl .tlg').length,ticks:document.querySelectorAll('svg.tl .tle').length,
        cur:document.querySelectorAll('svg.tl [data-cursor]').length};})()""")
    lis = info["lis"]
    check(len(lis) == len(tl), "[%s] the list holds every event (%d)" % (rid, len(tl)))
    got = [i for i, l in enumerate(lis) if l[1]]
    want = [i for i, e in enumerate(tl) if replay.is_ground_event(e["what"])]
    check(got == want and all("gnd" in lis[i][0] and "\u25b2" in lis[i][2] for i in got) and all("gnd" not in l[0] for i, l in enumerate(lis) if i not in got),
          "[%s] the %d events of the ground carry their mark (a triangle and the word ground) and no other event does" % (rid, len(want)), "%s against %s" % (got[:5], want[:5]))
    if r.has_ground:
        check(len(want) > 0, "[%s] the run on a ground has events of the ground" % rid)
        check(info["tri"] == len(want) and info["ticks"] > 0 and info["cur"] == 1,
              "[%s] the time line has a triangle for each event of the ground (%d), a tick for the others and a cursor" % (rid, len(want)),
              "%d triangles, %d ticks" % (info["tri"], info["ticks"]))
    else:
        check(info["tri"] == 0 and info["ticks"] == 0 and not want, "[%s] a run without ground has no time line of events and no mark" % rid)
    cmds = [(l[3], e["what"]) for l, e in zip(lis, tl) if e["what"].startswith("command:")]
    check(all(not RAW_COMMAND.search(tx) and ("command: " + replay.command_words(w[len("command:"):].strip())) in tx for tx, w in cmds),
          "[%s] no raw text of a message is left in the list: every command is the sentence of the command in force (%d commands)" % (rid, len(cmds)),
          str([tx for tx, _ in cmds if RAW_COMMAND.search(tx)][:2]))
    # the event of the moment tells the same, with the mark for an event of the ground
    bad = []
    for e in tl[::max(1, len(tl) // 12)] + gnd[:3]:
        br.eval("brodyReplay.seek(%r)" % e["t"])
        now = br.eval("document.querySelector('[data-r=event]').textContent")
        want_t = replay.readings(r, e["t"])[0]["event"]
        last = [x for x in tl if x["t"] <= e["t"] + 1e-9][-1]
        if now != want_t or RAW_COMMAND.search(now) or (replay.is_ground_event(last["what"]) != ("\u25b2" in now)):
            bad.append("%.2f s: %r" % (e["t"], now))
    check(not bad, "[%s] the event of the moment is the sentence (and the mark for an event of the ground) at %d instants" % (rid, len(tl[::max(1, len(tl) // 12)]) + len(gnd[:3])), "; ".join(bad[:2]))


def event_unit_tests(br):
    """The five events of the ground and the ones that are not, in Python and in the script; the words of a command in both."""
    py = [replay.is_ground_event(x) for x in GROUND_SAMPLES + NOT_GROUND]
    js = br.eval("%s.map(function(x){return brodyReplay.isGroundEvent(x);})" % json.dumps(list(GROUND_SAMPLES + NOT_GROUND)))
    want = [True] * len(GROUND_SAMPLES) + [False] * len(NOT_GROUND)
    check(py == want and js == want, "the five events of the ground are told from the others, in Python and in the script")
    raws = ["command: twist vx_m_s 0.072", "command: stand", "command: twist vx_m_s 0.05, wz_rad_s 0.1 (not taken)", "command: pose z_m 0.06", "state: walking"]
    js = br.eval("%s.map(function(x){return brodyReplay.eventText(x);})" % json.dumps(raws))
    check(js == [replay.event_text(x) for x in raws] and js[0] == "command: walk forward at 72 mm/s" and js[4] == "state: walking",
          "an event with a command is said as the sentence, in Python and in the script", str(js))


def ground_tests(br, base, site, rid):
    r = load(site, rid)
    frames = r.frames()
    names = r.trace["legs"]
    room = proj.room_fit(frames)
    D = r.duration
    P = proj.ground_pieces(r.run["ground"])
    H = height_oracle(r)
    mount = {l["name"]: l["mount"] for l in r.run["robot"]["legs"]}
    carpets = [p for p in P if p["kind"] == "carpet"]
    # the trace and the ground agree: a foot that touches stands on the ground of run.json (the carpet gives, so it is left out there)
    worst, who = 0.0, ""
    for i, F in enumerate(frames):
        for k, nm in enumerate(names):
            fx, fy, fz = F["legs"][k][3]
            if F["touch"][k] and not any(c["x"] <= fx < c["x"] + c["width"] for c in carpets):
                d = abs(fz - H(fx))
                if d > worst:
                    worst, who = d, "%s at %.2f s" % (nm, i / 20.0)
    check(worst * proj.VERT_S <= 1.5, "[%s] every foot that touches stands on the ground of run.json (worst %.2f mm = %.2f px, %s)" % (rid, worst, worst * proj.VERT_S, who))
    # the instants: spread over the run, the first event of each kind of ground event, and the ones on each piece
    times = set(spread(D, 7))
    for kind in replay.GROUND_EVENTS:
        first = next((e for e in r.run["timeline"] if e["what"].startswith(kind)), None)
        if first:
            times.add(round(first["t"] * 20) / 20)
    for p in P:     # and the instant where the body is over the middle of each piece (a piece that goes on for ever: 100 mm in)
        xa, xb = proj.piece_extent(p)
        mid = (xa + xb) / 2.0 if xb < proj.BIG else xa + 100.0
        times.add(min(range(len(frames)), key=lambda j: abs(frames[j]["pos"][0] - mid)) / 20.0)
    times = sorted(times)
    br.call("Emulation.setDeviceMetricsOverride", width=1400, height=1000, deviceScaleFactor=1, mobile=False)
    br.goto(base + "run/%s.html" % rid)
    for view in proj.VIEWS:
        bad_pad, bad_prof, bad_band, bad_scene, bad_lab, soft_seen, n_pad, n_prof = [], [], [], [], [], 0, 0, 0
        for mode in (("follow", "room") if view == "top" else ("follow",)):
            for t in times:
                br.eval("brodyReplay.setMode(%s); brodyReplay.seek(%r)" % (js_str(mode), t))
                i = r.frame_index(t)
                F = frames[i]
                v = proj.View(view, F, mode, room)
                trail = [(f["pos"][0], f["pos"][1]) for f in frames[:i + 1:2]]
                want = proj.scene(view, F, mode, room, trail, names, P)
                have = br.eval("brodyReplay.scene(%s, %r, %s)" % (js_str(view), t, js_str(mode)))
                bad_scene += ["%s@%.2f" % (k, t) for k in want if k not in have or any(a not in have[k] or not numeric_close(str(want[k][a]), str(have[k][a])) for a in want[k])][:2]
                dom = br.eval("""(function(){var svg=document.querySelector('svg[data-view=%s]'),f=svg.getBoundingClientRect(),o={k:f.width/%d,x:f.left,y:f.top,e:{}};
                  Array.prototype.forEach.call(svg.querySelectorAll('[data-e]'),function(e){var b=e.getBoundingClientRect(),a={};
                    Array.prototype.forEach.call(e.attributes,function(x){a[x.name]=x.value;});
                    o.e[e.getAttribute('data-e')]={a:a,t:e.textContent,c:[b.left+b.width/2,b.top+b.height/2],b:[b.left,b.top,b.right,b.bottom]};});return o;})()""" % (js_str(view), proj.W))
                k = dom["k"]
                if view != "top":
                    # a foot that touches has the ground under it drawn, within 1.5 px; a foot in the air has none
                    for n, nm in enumerate(names):
                        foot, pad = dom["e"]["foot-" + nm], dom["e"]["pad-" + nm]
                        if F["touch"][n]:
                            n_pad += 1
                            d = math.hypot(foot["c"][0] - pad["c"][0], foot["c"][1] - pad["c"][1]) / k
                            if pad["a"].get("display") != "inline" or d > 1.5:
                                bad_pad.append("%s@%.2f %.1f px" % (nm, t, d))
                            if view == "obl":     # the point of the ground under the foot, from the oracle
                                fx, fy, fz = F["legs"][n][3]
                                ex, ey = v.xy((fx, fy, H(fx)))
                                if math.hypot(pad["c"][0] - dom["x"] - ex * k, pad["c"][1] - dom["y"] - ey * k) / k > 1.5:
                                    bad_pad.append("%s@%.2f obl oracle" % (nm, t))
                        elif pad["a"].get("display") != "none":
                            bad_pad.append("%s@%.2f shown for a foot in the air" % (nm, t))
                if view in ("side", "front"):
                    # the profile has the heights of the ground at the points of the cut line, whatever the heading
                    prof = parse_points(dom["e"]["floor"]["a"]["points"])
                    kx = v.ch if view == "side" else -v.sh
                    for px in range(8, proj.W, 24):
                        x = v.x0 + (kx * (px - proj.W / 2.0) / v.s if abs(kx) > 1e-9 else 0.0)
                        got = interp(prof, float(px))
                        if got is None:
                            continue
                        n_prof += 1
                        want_y = proj.FLOOR_Y - v.s * H(x)
                        near_face = any(abs(x - m) * v.s < 1.5 / max(abs(kx), 1e-9) for m in proj.ground_marks(P)) if abs(kx) > 1e-9 else False
                        if abs(got - want_y) > 0.5 and not near_face:
                            bad_prof.append("%s@%.2f px %d: %.1f against %.1f" % (view, t, px, got, want_y))
                    if carpets and dom["e"]["soft"]["a"].get("d"):
                        soft_seen += 1
                if view == "top":
                    # the band of each piece is where the piece is, and a foot is inside the band of a piece iff its x is in the piece
                    for n_, p in enumerate(P):
                        xa, xb = proj.piece_extent(p)
                        b = dom["e"]["gb-%d" % n_]
                        ya, yb = v.xy((xa, v.cy, 0))[1], v.xy((xb, v.cy, 0))[1]
                        lo, hi = max(min(ya, yb), -2.0), min(max(ya, yb), proj.H + 2.0)
                        if hi - lo <= 0:
                            if b["a"].get("display") != "none":
                                bad_band.append("%d@%.2f shown out of view" % (n_, t))
                            continue
                        got = parse_points(b["a"].get("points", ""))
                        if len(got) < 4:
                            bad_band.append("%d@%.2f no band drawn" % (n_, t))
                            continue
                        if abs(min(q[1] for q in got) - lo) > 1.5 or abs(max(q[1] for q in got) - hi) > 1.5:
                            bad_band.append("%d@%.2f rows %.1f..%.1f against %.1f..%.1f" % (n_, t, min(q[1] for q in got), max(q[1] for q in got), lo, hi))
                        for n, nm in enumerate(names):
                            if not F["touch"][n]:
                                continue
                            fx = F["legs"][n][3][0]
                            if min(abs(fx - xa), abs(fx - xb)) * v.s < 1.5:
                                continue
                            fy = (dom["e"]["foot-" + nm]["c"][1] - dom["y"]) / k
                            inside = xa < fx < xb
                            if inside != (min(got[0][1], got[2][1]) - 1.5 <= fy <= max(got[0][1], got[2][1]) + 1.5):
                                bad_band.append("%s@%.2f foot in the wrong band %d" % (nm, t, n_))
                # the labels of the pieces and the names of the legs do not meet, and are inside the frame
                if view != "obl":
                    glabs = [(e["t"], e["b"]) for key, e in dom["e"].items() if key.startswith("g-lab-") and e["a"].get("display") != "none" and e["t"]]
                    legl = [(e["t"], e["b"]) for key, e in dom["e"].items() if key.startswith("lab-") and e["a"].get("display") != "none" and e["t"]]
                    for tx, bb in glabs:
                        if bb[0] < dom["x"] - 0.5 or bb[2] > dom["x"] + proj.W * k + 0.5 or bb[1] < dom["y"] - 0.5 or bb[3] > dom["y"] + proj.H * k + 0.5:
                            bad_lab.append("%s@%.2f cut" % (tx, t))
                        for t2, b2 in glabs + legl:
                            if (t2, b2) != (tx, bb) and min(bb[2], b2[2]) - max(bb[0], b2[0]) > 0.5 and min(bb[3], b2[3]) - max(bb[1], b2[1]) > 0.5:
                                bad_lab.append("%s and %s@%.2f meet" % (tx, t2, t))
        tag = "[%s] view %s" % (rid, view)
        check(not bad_scene, "%s: with the ground, the script computes the drawing that proj.py computes (%d instants)" % (tag, len(times)), "differs: %s" % bad_scene[:3])
        if view != "top":
            check(n_pad > 0 and not bad_pad, "%s: every foot that touches is within 1.5 px of the ground drawn under it, a foot in the air has none (%d feet)" % (tag, n_pad), "; ".join(bad_pad[:3]))
        if view in ("side", "front"):
            check(n_prof > 0 and not bad_prof, "%s: the profile has the heights of `ground` at %d sampled points of the cut line" % (tag, n_prof), "; ".join(bad_prof[:3]))
            if carpets:
                check(soft_seen > 0, "%s: the carpet is marked as soft with its strokes when the cut meets it" % tag)
        if view == "top":
            check(not bad_band, "%s: the bands are where the pieces are and a foot is inside the band of a piece exactly when it stands on it" % tag, "; ".join(bad_band[:3]))
        if view != "obl":
            check(not bad_lab, "%s: the labels of the pieces are inside the frame and no label of a piece meets a name of a leg or another label" % tag, "; ".join(bad_lab[:3]))
    # the labels say what the pieces are (at an instant where every piece shows in the view from above)
    br.eval("brodyReplay.setMode('room'); brodyReplay.seek(%r)" % times[len(times) // 2])
    txt = br.eval("""(function(){var o=[];Array.prototype.forEach.call(document.querySelectorAll('svg[data-view=top] [data-e^="g-lab-"]'),
      function(e){if(e.getAttribute('display')!=='none')o.push(e.textContent);});return o;})()""")
    check(set(txt) == {proj.piece_text(p) for p in P} and all(re.match(r"sill \d+ mm|step [+-]\d+ mm|ramp \d+\u00b0|carpet$", t) for t in txt),
          "[%s] from above every piece has its label (%s)" % (rid, ", ".join(txt)))
    # the legend, the faces and the oblique surface are in the page
    info = br.eval("""(function(){return {legend:document.querySelectorAll('.glegend').length,
      faces:(document.querySelector('svg[data-view=top] [data-e=gfaces]')||{getAttribute:function(){return ''}}).getAttribute('d'),
      wall:(document.querySelector('svg[data-view=obl] [data-e=g-wall]')||{getAttribute:function(){return ''}}).getAttribute('d'),
      top:(document.querySelector('svg[data-view=obl] [data-e=g-top]')||{getAttribute:function(){return ''}}).getAttribute('d'),
      flat:document.querySelectorAll('svg[data-view=side] line.floor').length};})()""")
    check(info["legend"] == 1 and info["flat"] == 0 and info["top"], "[%s] the legend of the ground is there and the flat floor line is not (the profile is)" % rid)


def no_ground_tests(br, base, rid):
    br.goto(base + "run/%s.html" % rid)
    n = br.eval("""document.querySelectorAll('.gband,.gface,.pad,.glab,.gwall,.gtop,.soft,.glegend,svg.tl,.gmark,li.gnd,polyline.floor').length""")
    flat = br.eval("document.querySelectorAll('svg[data-view=side] line.floor,svg[data-view=front] line.floor').length")
    has = br.eval("brodyReplay.ground")
    check(n == 0 and flat == 2 and has is None, "[%s] a run without ground has no element of a ground: the flat floor line, no band, no tick, no legend, no time line" % rid, str(n))


def nojs_ground_tests(br, base, site, rid):
    """With JavaScript off the first instant is drawn with its ground."""
    r = load(site, rid)
    P = proj.ground_pieces(r.run["ground"])
    br.call("Emulation.setScriptExecutionDisabled", value=True)
    try:
        br.goto(base + "run/%s.html" % rid, ready=None)
        info = br.eval("""(function(){var q=function(v,k){var e=document.querySelector('[data-views] svg[data-view='+v+'] [data-e='+k+']');return e?e.getAttribute('points')||e.getAttribute('d'):null;};
          return {side:q('side','floor'),front:q('front','floor'),band:q('top','gb-0'),top:q('obl','g-top'),
            pads:document.querySelectorAll('[data-views] .pad').length,tl:document.querySelectorAll('svg.tl .tlg').length,
            legend:document.querySelectorAll('.glegend').length};})()""")
        F = r.frames()[0]
        names = r.trace["legs"]
        room = proj.room_fit(r.frames())
        want = {v: proj.scene(v, F, "follow", room, [(F["pos"][0], F["pos"][1])], names, P) for v in ("side", "front", "top", "obl")}
        check(info["side"] == want["side"]["floor"]["points"] and info["front"] == want["front"]["floor"]["points"] and info["band"] == want["top"]["gb-0"]["points"]
              and info["top"] == want["obl"]["g-top"]["d"] and info["pads"] == 24 and info["legend"] == 1,
              "[%s] without JavaScript: the first instant is drawn with its ground (profiles, band, oblique surface, ticks under the feet, legend)" % rid)
        n_g = sum(1 for e in r.run["timeline"] if replay.is_ground_event(e["what"]))
        check(info["tl"] == n_g, "[%s] without JavaScript: the time line has its %d events of the ground" % (rid, n_g))
    finally:
        br.call("Emulation.setScriptExecutionDisabled", value=False)


RGB = re.compile(r"-?\d+(?:\.\d+)?")


def rgb(text):
    """The three numbers of a computed colour, 0 to 255 (rgb(...) or color(srgb ...))."""
    v = [float(x) for x in RGB.findall(text)[:3]]
    return [x * 255 if "srgb" in text else x for x in v]


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def senses_tests(br, base, site, rid, plain=None):
    """A run that records the senses: in every view a foot that touches as sensed is red, the redder the more pressure
    it senses (one scale, 0 to the end of the sensor's), a foot that does not is a ring, a sensor that is not trusted is
    dashed and not red, a disagreement with the floor has an orange outline; the legend, the table of the pressures, the
    centre of pressure, the charts; the same without script; a run without senses has none of it."""
    r = load(site, rid)
    frames, names, room = r.frames(), r.trace["legs"], proj.room_fit(r.frames())
    lost = [(e["t"], e["what"]) for e in r.run["timeline"] if e["what"].endswith("is not trusted")]
    check(bool(lost), "[%s] the run with senses has an event of a sensor that stops being trusted" % rid)
    t_lost = lost[0][0] if lost else r.duration / 2
    leg = lost[0][1].split()[3] if lost else names[0]
    dis = next((i / 20.0 for i, F in enumerate(frames) if any(bool(F["touch"][k]) != bool(F["sensed"]["touch"][k]) for k in range(8))), None)
    check(dis is not None, "[%s] the run has an instant where the sensed touch and the floor's disagree" % rid)
    walking = next((i / 20.0 for i, F in enumerate(frames) if sum(F["sensed"]["touch"]) == 4 and max(F["sensed"]["kpa"]) > 12), 1.0)
    instants = [0.0, walking, round((t_lost + 1.0) * 20) / 20] + ([dis] if dis is not None else [])
    br.call("Emulation.setDeviceMetricsOverride", width=1400, height=1000, deviceScaleFactor=1, mobile=False)
    br.goto(base + "run/%s.html" % rid)
    seen = {"red": 0, "ring": 0, "bad": 0, "dis": 0}
    for t in instants:
        i = r.frame_index(t)
        F = frames[i]
        trail = [(f["pos"][0], f["pos"][1]) for f in frames[:i + 1:2]]
        for view in proj.VIEWS:
            br.eval("brodyReplay.setMode('follow'); brodyReplay.seek(%r)" % t)
            want = {k: v for k, v in proj.scene(view, F, "follow", room, trail, names).items() if k.startswith(("foot-", "cop-"))}
            have = br.eval("brodyReplay.scene(%s, %r, 'follow')" % (js_str(view), t))
            diffs = [k for k in want if k not in have or any(a not in have[k] or not numeric_close(str(want[k][a]), str(have[k][a])) for a in want[k])]
            check(not diffs, "senses, view %s at %.2f s: the script computes the pressure, the trust and the marks that proj.py computes" % (view, t), "differs: %s" % diffs[:3])
        dom = br.eval("""(function(){var o={},bg=getComputedStyle(document.body).backgroundColor;
          Array.prototype.forEach.call(document.querySelectorAll('svg[data-view] .foot'),function(e){var c=getComputedStyle(e),v=e.closest('svg').getAttribute('data-view'),n=e.getAttribute('data-e').slice(5);
          (o[v]=o[v]||{})[n]=[e.getAttribute('data-sensed'),e.getAttribute('data-trusted'),e.getAttribute('data-dis'),c.fill,c.stroke,c.strokeDasharray,e.getAttribute('data-touch')];});
          return {feet:o,bg:bg,panel:getComputedStyle(document.querySelector('svg[data-view=top] .panel')).fill};})()""")
        bgc = rgb(dom["bg"])
        for view, feet in dom["feet"].items():
            check(len(feet) == 8, "senses, view %s at %.2f s: eight feet" % (view, t))
            ok_f = [(F["sensed"]["kpa"][k], rgb(feet[nm][3]), nm) for k, nm in enumerate(names)
                    if feet[nm][0] == "1" and feet[nm][1] == "1" and feet[nm][2] == "0"]
            for p, col, nm in ok_f:
                check(dist(col, bgc) > 20 and col[0] > col[2] + 25 and col[0] >= col[1], "senses, view %s at %.2f s: foot %s with %.1f kPa is red" % (view, t, nm, p),
                      "fill %s" % col)
            ok_f.sort()
            grows = all(dist(b[1], bgc) >= dist(a[1], bgc) - 2 for a, b in zip(ok_f, ok_f[1:]))
            check(grows, "senses, view %s at %.2f s: the redness grows with the pressure (%s)" % (view, t, ", ".join("%.1f" % x[0] for x in ok_f)))
            if len(ok_f) >= 2 and ok_f[-1][0] - ok_f[0][0] > 3.0:
                check(dist(ok_f[-1][1], bgc) > dist(ok_f[0][1], bgc) + 8, "senses, view %s at %.2f s: %.1f kPa is redder than %.1f kPa" % (view, t, ok_f[-1][0], ok_f[0][0]))
            seen["red"] += len(ok_f)
            rings = [nm for nm in names if feet[nm][0] == "0" and feet[nm][1] == "1" and feet[nm][2] == "0"]
            check(all(dist(rgb(feet[nm][3]), bgc) < 3 for nm in rings), "senses, view %s at %.2f s: a foot with no touch sensed is a ring (the fill of the page)" % (view, t))
            seen["ring"] += len(rings)
            untr = [nm for nm in names if feet[nm][1] == "0"]
            check(all(feet[nm][5] != "none" and rgb(feet[nm][4])[0] < 200 or rgb(feet[nm][4])[2] > rgb(feet[nm][4])[0] for nm in untr),
                  "senses, view %s at %.2f s: a sensor that is not trusted is dashed and not red" % (view, t), str([feet[nm][3:6] for nm in untr][:1]))
            seen["bad"] += len(untr)
            ds = [nm for nm in names if feet[nm][2] == "1"]
            ordinary = next((nm for nm in names if feet[nm][0] == "1" and feet[nm][1] == "1" and feet[nm][2] == "0"), None)
            check(all(ordinary is None or feet[nm][4] != feet[ordinary][4] for nm in ds), "senses, view %s at %.2f s: a disagreement with the floor has an outline of its own" % (view, t))
            seen["dis"] += len(ds)
    check(all(seen[k] > 0 for k in seen), "senses: the instants tested show red feet, rings, a sensor not trusted and a disagreement", str(seen))
    br.eval("brodyReplay.seek(%r)" % instants[0])
    top = br.eval("""(function(){var svg=document.querySelector('svg[data-view=top]');return {cop:getComputedStyle(svg.querySelector('.cop')).display,
      legend:document.querySelectorAll('.legend').length,ticks:(document.querySelector('.lticks')||{}).textContent,
      scale:getComputedStyle(document.querySelector('.lscale')).backgroundImage.indexOf('gradient')>=0,
      head:Array.prototype.map.call(document.querySelectorAll('table.servos thead th'),function(h){return h.textContent;})};})()""")
    end = r.run["senses"]["feet_range_kpa"]
    check(top["legend"] == 1 and ("%g kPa" % end) in top["ticks"] and top["scale"], "senses: the legend with the scale 0 to %g kPa is there" % end, str(top["ticks"]))
    check("Pressure" in top["head"], "senses: the table of the legs has a column of pressure")
    for t in instants:
        br.eval("brodyReplay.seek(%r)" % t)
        txt = br.eval("(function(){var o={};Array.prototype.forEach.call(document.querySelectorAll('[data-r]'),function(e){o[e.getAttribute('data-r')]=e.textContent;});return o;})()")
        bars = br.eval("(function(){var o={};Array.prototype.forEach.call(document.querySelectorAll('[data-w^=pw-]'),function(e){o[e.getAttribute('data-w')]=e.style.width;});return o;})()")
        want_txt, want_w = replay.readings(r, t)
        check(all(txt["pr-" + nm] == want_txt["pr-" + nm] and bars["pw-" + nm] == want_w["pw-" + nm] + "%" and txt["ft-" + nm] == want_txt["ft-" + nm] for nm in names),
              "senses at %.2f s: the table gives each foot its pressure in kPa and a bar, as replay.py computes" % t, str(txt.get("pr-" + leg)))
    br.eval("brodyReplay.seek(%r)" % instants[2])
    check("not trusted" in br.eval("document.querySelector('[data-r=\"ft-%s\"]').textContent" % leg), "senses: the table says that the sensor of foot %s is not trusted" % leg)
    ev = br.eval("Array.prototype.some.call(document.querySelectorAll('[data-ev] li'),function(l){return /is not trusted/.test(l.textContent);})")
    check(ev, "senses: the timeline lists the event of a sensor that is not trusted")
    ch = br.eval("""(function(){var f=Array.prototype.filter.call(document.querySelectorAll('.chart'),function(c){return /Pressure of the feet/.test(c.textContent);});
      return {n:f.length,marks:f.filter(function(c){return c.querySelector('line.mark')&&/end of the scale/.test(c.textContent);}).length,
      lines:f.map(function(c){return c.querySelectorAll('polyline.ln').length;})};})()""")
    check(ch["n"] == 2 and ch["marks"] == 2 and all(n >= 4 for n in ch["lines"]), "senses: two charts hold the eight pressures with the end of the scale marked", str(ch))
    # without scripts: the first instant has the same colours
    br.call("Emulation.setScriptExecutionDisabled", value=True)
    try:
        br.goto(base + "run/%s.html" % rid, ready=None)
        info = br.eval("""(function(){var o={},bg=getComputedStyle(document.body).backgroundColor;
          Array.prototype.forEach.call(document.querySelectorAll('[data-views] svg[data-view]'),function(s){o[s.getAttribute('data-view')]=
          Array.prototype.map.call(s.querySelectorAll('.foot'),function(e){return [e.getAttribute('data-sensed'),getComputedStyle(e).fill];});});
          return {feet:o,bg:bg,legend:document.querySelectorAll('.legend').length,cop:document.querySelectorAll('[data-views] .cop').length,
          pr:document.querySelectorAll('[data-r^=pr-]').length,marks:document.querySelectorAll('.chart line.mark').length};})()""")
        F0 = frames[0]
        check(all(len(v) == 8 for v in info["feet"].values()) and len(info["feet"]) == 4 and info["legend"] == 1 and info["cop"] == 1 and info["pr"] == 8 and info["marks"] >= 2,
              "[%s] without JavaScript: the eight feet in four views, the legend, the pressures and the end of the scale are there" % rid, str(info["legend"]))
        want = [("1" if F0["sensed"]["touch"][k] else "0") for k in range(8)]
        check(all([x[0] for x in v] == want for v in info["feet"].values()), "[%s] without JavaScript: the feet carry the sensed touch of the first instant" % rid)
        redp = [x for v in info["feet"].values() for x in v if x[0] == "1"]
        check(all(dist(rgb(x[1]), rgb(info["bg"])) > 20 for x in redp), "[%s] without JavaScript: a foot that touches as sensed is coloured" % rid)
    finally:
        br.call("Emulation.setScriptExecutionDisabled", value=False)
    if plain:
        br.goto(base + "run/%s.html" % plain)
        n = br.eval("document.querySelectorAll('[data-sensed],.legend,.cop,[data-r^=pr-]').length")
        check(n == 0 and "sensed" not in br.eval("document.querySelector('[data-r^=\"ft-\"]').textContent"),
              "[%s] a run without senses draws and says nothing of them" % plain, str(n))


def theme_tests(br, base, rid):
    out = {}
    for scheme in ("light", "dark"):
        br.media(**{"prefers-color-scheme": scheme})
        br.goto(base + "run/%s.html" % rid)
        out[scheme] = br.eval("getComputedStyle(document.body).backgroundColor")
    br.media(**{"prefers-color-scheme": "light"})
    check(out["light"] != out["dark"], "the page follows the system theme (light %s, dark %s)" % (out["light"], out["dark"]))


def phone_tests(br, base, rid):
    br.call("Emulation.setDeviceMetricsOverride", width=390, height=800, deviceScaleFactor=1, mobile=False)
    br.goto(base + "run/%s.html" % rid)
    info = br.eval("""(function(){var v=Array.prototype.map.call(document.querySelectorAll('[data-views] svg[data-view]'),function(s){var r=s.getBoundingClientRect();return [r.left,r.top,r.width];});
      return {v:v,sw:document.documentElement.scrollWidth,cw:document.documentElement.clientWidth};})()""")
    stacked = all(abs(info["v"][k][0] - info["v"][0][0]) < 1 and info["v"][k][1] > info["v"][k - 1][1] + 100 for k in range(1, 4))
    check(stacked, "at 390 px the four views stack in one column")
    check(info["sw"] <= info["cw"] + 1, "at 390 px the page does not scroll sideways", "%d against %d" % (info["sw"], info["cw"]))
    br.call("Emulation.setDeviceMetricsOverride", width=1400, height=1000, deviceScaleFactor=1, mobile=False)


def page_shot(br, path, width, height=900):
    br.call("Emulation.setDeviceMetricsOverride", width=width, height=height, deviceScaleFactor=1, mobile=False)
    time.sleep(0.3)
    h = br.eval("Math.max(document.documentElement.scrollHeight, document.body.scrollHeight)")
    r = br.call("Page.captureScreenshot", format="png", captureBeyondViewport=True, clip={"x": 0, "y": 0, "width": width, "height": h, "scale": 1})
    with open(path, "wb") as f:
        f.write(base64.b64decode(r["data"]))


def shots(br, base, site, walk, failed, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    mid = round(load(site, walk).duration / 2 * 20) / 20
    for width in (1400, 390):
        for theme in ("light", "dark"):
            br.call("Emulation.setDeviceMetricsOverride", width=width, height=900, deviceScaleFactor=1, mobile=False)
            br.goto(base + "run/%s.html?t=%s&theme=%s" % (walk, mid, theme))
            page_shot(br, out / ("walk-%d-%s.png" % (width, theme)), width)
            br.shot(str(out / ("walk-%d-%s-replay.png" % (width, theme))), "[data-replay]")
    if failed:
        br.goto(base + "run/%s.html?t=%s&theme=light" % (failed, load(site, failed).first_failure_time() or 0))
        page_shot(br, out / "failed-1400-light.png", 1400)
    br.goto(base + "history.html?theme=light", ready=None)
    page_shot(br, out / "history-1400-light.png", 1400)
    br.goto(base + "body.html?theme=light", ready=None)
    page_shot(br, out / "body-1400-light.png", 1400)
    br.goto(base + "run/%s.html?t=%s&mode=room&theme=dark" % (walk, mid))
    br.shot(str(out / "walk-1400-dark-room.png"), "[data-views]")
    print("screenshots in %s" % out)


def main():
    ap = argparse.ArgumentParser(description="Tests the replay of a built site in a headless Chrome.")
    ap.add_argument("site")
    ap.add_argument("--chrome")
    ap.add_argument("--shots", metavar="DIR")
    ap.add_argument("--real-runs", action="store_true",
                    help="the site holds the runs of the emulator only, no fixture: the walk run is the longest passed run "
                         "(any run if none passed) and the checks about a person in the room are left out")
    ap.add_argument("--browser-sample", type=int, metavar="N",
                    help="replay only the newest N runs of each scenario and the oldest one of each (default: all), so that the "
                         "time does not grow with the history")
    a = ap.parse_args()
    site = os.path.abspath(a.site)
    chrome = find_chrome(a.chrome)
    if not chrome:
        print("FAIL  no Chrome or Chromium found (use --chrome or $CHROME)")
        return 1
    index = json.loads((Path(site) / "runs" / "index.json").read_text(encoding="utf-8"))
    def has_person(rid):
        run = load(site, rid)
        return not run.has_ground and any(F["people"] and F["people"][0][0] for F in run.frames())
    # the run the whole test replays: a passed run of 20 s or more with a person in it (the fixture walk); the other
    # runs of the site (the scenarios of the emulator) are replayed once each, below
    walk = next((r["id"] for r in index if r["result"] == "passed" and r["duration_s"] >= 20 and has_person(r["id"])), None)
    failed = next((r["id"] for r in index if r["result"] == "failed"), None)
    others = [r["id"] for r in index if r["id"] not in (walk, failed) and r["duration_s"] >= 1]
    person = True
    if a.real_runs and not walk:
        pool = [r for r in index if r["result"] == "passed"] or index
        walk = max(pool, key=lambda r: r["duration_s"])["id"] if pool else None
        person = False
        failed = next((r["id"] for r in index if r["result"] == "failed" and r["id"] != walk), None)
        others = [r["id"] for r in index if r["id"] not in (walk, failed) and r["duration_s"] >= 1]
    if a.browser_sample is not None:
        keep = set()
        for sc in {r["scenario"] for r in index}:
            ids = [r["id"] for r in index if r["scenario"] == sc]   # newest first, as build.py writes the index
            keep.update(ids[:a.browser_sample] + ids[-1:])
        others = [i for i in others if i in keep]
    if not walk:
        print("FAIL  the site holds no passed run of 20 s or more with a person to test (add one made by make-fixture.py --variant walk)")
        return 1
    print("== the browser (%s); the walk run is %s" % (chrome, walk))
    srv = serve(site)
    base = "http://127.0.0.1:%d/" % srv.server_address[1]
    br = Browser(chrome)
    try:
        replay_tests(br, base, site, walk, person)
        D = load(site, walk).duration
        br.call("Emulation.setDeviceMetricsOverride", width=1400, height=1000, deviceScaleFactor=1, mobile=False)
        br.goto(base + "run/%s.html" % walk)
        label_tests(br, walk, D, 12)
        no_ground_tests(br, base, walk)
        event_unit_tests(br)
        event_tests(br, base, site, walk)
        caption_tests(br, walk, D)
        command_tests(br, base, site, walk, person)
        table_tests(br, base, walk)
        twist_id = next((r["id"] for r in index if r["scenario"] == "walk_2m"), None)
        if twist_id:
            seen = command_tests(br, base, site, twist_id, False)
            check("stand up" in seen and "walk forward at 72 mm/s" in seen,
                  "[%s] the page of a run of the emulator reads 'stand up' and 'walk forward at 72 mm/s'" % twist_id, str(seen))
        nojs_tests(br, base, site, walk, any(r["id"] == walk and r["result"] == "failed" for r in index))
        if failed:
            br.problems.clear()
            br.goto(base + "run/%s.html" % failed)
            br.eval("brodyReplay.seek(%r)" % (load(site, failed).first_failure_time() or 0))
            br.drain(0.3)
            check(not br.problems, "[%s] the page of the failed run loads and replays without error" % failed, "; ".join(br.problems[:2]))
            nojs_tests(br, base, site, failed, True)
        for rid in others:
            run = load(site, rid)
            br.problems.clear()
            br.goto(base + "run/%s.html" % rid)
            for t in (0, run.duration / 2, run.first_failure_time() or run.duration):
                br.eval("brodyReplay.seek(%r)" % t)
                check(abs(br.eval("brodyReplay.time()") - t) < 1e-6, "[%s] seeks to %.2f s" % (rid, t))
            br.drain(0.3)
            check(not br.problems, "[%s] the page loads and replays without error" % rid, "; ".join(br.problems[:2]))
            label_tests(br, rid, run.duration, 5)
            check(not re.search(r"_m_s|_rad|twist|pose", br.eval("document.querySelector('[data-r=command]').textContent")),
                  "[%s] the command in force is a sentence, not the text of the message" % rid)
            nojs_tests(br, base, site, rid, run.first_failure_time() is not None)
            event_tests(br, base, site, rid)
            if run.has_ground:
                ground_tests(br, base, site, rid)
                nojs_ground_tests(br, base, site, rid)
            else:
                no_ground_tests(br, base, rid)
        sensed_id = next((r["id"] for r in index if load(site, r["id"]).has_senses and any(
            e["what"].endswith("is not trusted") for e in load(site, r["id"]).run["timeline"])), None)
        if sensed_id:
            br.problems.clear()
            senses_tests(br, base, site, sensed_id, next((r["id"] for r in index if not load(site, r["id"]).has_senses), None))
            br.call("Emulation.setDeviceMetricsOverride", width=1400, height=1000, deviceScaleFactor=1, mobile=False)
            br.goto(base + "run/%s.html" % sensed_id)
            label_tests(br, sensed_id, load(site, sensed_id).duration, 8)
            table_tests(br, base, sensed_id)
            check(not br.problems, "[%s] the page with senses loads and replays without error" % sensed_id, "; ".join(br.problems[:2]))
        else:
            print("note  no run with a sensor that is not trusted in the site: the senses are not tested in the browser")
        theme_tests(br, base, walk)
        phone_tests(br, base, walk)
        br.problems.clear()
        br.goto("file://%s/run/%s.html" % (site, walk))
        br.eval("brodyReplay.seek(5)")
        br.drain(0.3)
        check(br.eval("brodyReplay.time()") == 5 and not br.problems, "the page opens from the disk (file://) and replays, with nothing fetched",
              "; ".join(br.problems[:2]))
        if a.shots:
            br.goto(base + "index.html", ready="window.brodyReplay")
            shots(br, base, site, walk, failed, a.shots)
    finally:
        br.close()
        srv.shutdown()
    print("%d checks, %d failed" % (CHECKS[0], len(FAILS)))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
