"""The replay section of a run page: the four views, the readings, the controls, the data (standard library only).

What the page shows without JavaScript is what this file writes: the first instant (and, for a failed run, the
instant of the first failed check), drawn by `proj.py`. `assets/replay.js` redraws the same elements at every step
and fills the same readings, with the same rules (`readings()` below is the Python half).
"""
import json
import math
import re
from decimal import ROUND_HALF_UP, Decimal
from html import escape

import proj
import runmodel

SERIES_KEPT = ("state", "stability_margin", "bus_a_exchange_ms", "bus_b_exchange_ms", "bus_a_failed", "bus_b_failed",
               "voltage", "power")
ACTOR_WORD = {"env": "world", "host": "host", "body": "body"}
STATE_NONE = "not recorded"
SENSE_HELP = (" With the senses, a foot that touches as the body senses it is red, the more the pressure it senses (the legend gives the scale; "
              "the table of the legs gives the number); in the view from above the diamond is the centre of pressure as sensed, next to the centre of mass (the cross).")


def esc(s):
    return escape(str(s), quote=True)


def num(v, nd=1):
    """nd decimals, a tie rounded away from zero as in JavaScript's toFixed (the script prints the same text)."""
    if v is None:
        return None
    s = str(Decimal(v).quantize(Decimal(1).scaleb(-nd), ROUND_HALF_UP))
    return s[1:] if s.startswith("-") and not s.strip("-0.") else s


def short(v):
    """A magnitude for a sentence: whole above 10, one decimal below, no trailing .0 ('' when it rounds to nothing)."""
    t = num(abs(v), 0 if abs(v) >= 10 else 1)
    t = t[:-2] if t.endswith(".0") else t
    return "" if t == "0" else t


def signed(v):
    t = short(v)
    return ("-" if v < 0 and t else "") + (t or "0")


def join_words(parts):
    return parts[0] if len(parts) == 1 else ", ".join(parts[:-1]) + " and " + parts[-1]


_ARG = re.compile(r"^([a-z][a-z0-9_]*) (-?[0-9]+(?:\.[0-9]*)?(?:e[+-]?[0-9]+)?)$")
_NOT_TAKEN = " (not taken)"


def command_words(raw):
    """The command in force as a sentence with units, from the text of the message ('twist vx_m_s 0.072' is 'walk forward at
    72 mm/s'). Every kind of message a host sends is covered (hello, stand, sit, twist, pose, stop); anything else, or a
    kind with arguments it does not know, is the raw text. The script (`words()` in replay.js) does the same."""
    text = raw
    tail = ""
    if text.endswith(_NOT_TAKEN):
        text, tail = text[:-len(_NOT_TAKEN)], _NOT_TAKEN
    kind, _, rest = text.partition(" ")
    args = {}
    for part in (rest.split(", ") if rest else []):
        m = _ARG.match(part.strip())
        if not m:
            return raw
        args[m.group(1)] = float(m.group(2))
    fixed = {"hello": "open the session", "stand": "stand up", "sit": "sit down", "stop": "stop"}
    if kind in fixed and not args:
        return fixed[kind] + tail
    if kind == "twist" and set(args) <= {"vx_m_s", "vy_m_s", "wz_rad_s"}:
        vx, vy, wz = (args.get(k, 0.0) for k in ("vx_m_s", "vy_m_s", "wz_rad_s"))
        parts = []
        for v, up, down, unit, k in ((vx, "walk forward", "walk backward", " mm/s", 1000.0), (vy, "step left", "step right", " mm/s", 1000.0),
                                     (wz, "turn left", "turn right", "\u00b0/s", 180.0 / math.pi)):
            n = short(v * k)
            if n:
                parts.append("%s at %s%s" % (up if v > 0 else down, n, unit))
        return (join_words(parts) if parts else "stand still, no motion asked") + tail
    if kind == "pose" and args and set(args) <= {"z_m", "roll_rad", "pitch_rad", "yaw_rad"}:
        parts = []
        if "z_m" in args:
            parts.append("height %s mm" % signed(args["z_m"] * 1000.0))
        for k, nm in (("roll_rad", "roll"), ("pitch_rad", "pitch"), ("yaw_rad", "yaw")):
            if k in args:
                parts.append("%s %s\u00b0" % (nm, signed(args[k] * 180.0 / math.pi)))
        return "hold the body at " + join_words(parts) + tail
    return raw


def servo_ids(r):
    """The servo numbers the run has a series for, in order: 11, 12, 13, 21, ..."""
    out = []
    for leg in range(1, 9):
        for j in (1, 2, 3):
            out.append("%d" % (leg * 10 + j))
    return out


def far_of(legs_mount):
    def f(view, name):
        if view == "side":
            return name.startswith("L")
        if view == "front":
            return legs_mount[name][0] < 0
        if view == "obl":
            return name.startswith("R")
        return False
    return f


def data_json(r):
    """The data of the page: the trace as written (deltas included, the script sums them) and what the readings need."""
    s = r.run["series"]
    keep = {}
    for k, v in s.items():
        if k in SERIES_KEPT or (k.startswith("servo_") and k.endswith(("_load", "_temperature"))):
            keep[k] = {"unit": v["unit"], "points": v["points"]}
    t = r.trace
    d = {
        "duration": r.duration,
        "rate": t["rate_hz"],
        "names": t["legs"],
        "max_people": t.get("max_people", 0),
        "layout": [[e["name"], e["size"], bool(e.get("delta"))] for e in t["layout"]],
        "frames": t["frames"],
        "events": [[e["t"], e["actor"], e["part"], e["what"]] for e in r.run["timeline"]],
        "series": keep,
        "state_words": runmodel.STATE_WORDS,
        "failure_t": r.first_failure_time(),
    }
    if r.has_senses:
        d["feet_range"] = r.run["senses"]["feet_range_kpa"]
    return json.dumps(d, separators=(",", ":"), ensure_ascii=False).replace("</", "<\\/")


def series_value(r, name, t):
    s = r.run["series"].get(name)
    return runmodel.series_at(s["points"], s["unit"], t) if s else None


def readings(r, t, frame=None):
    """What is written next to the views at time t: {key: text} and {key: bar width in %}. The script computes the same."""
    txt, wid = {}, {}
    D = r.duration
    txt["time"] = "%s s / %s s" % (num(t, 2), num(D, 2))
    st = series_value(r, "state", t)
    txt["state"] = runmodel.STATE_WORDS.get(int(st), "state %d" % int(st)) if st is not None else STATE_NONE
    cmd = None
    ev = None
    for e in r.run["timeline"]:
        if e["t"] <= t + 1e-9:
            ev = e
            if e["what"].startswith("command:"):
                cmd = e["what"][len("command:"):].strip()
    txt["command"] = command_words(cmd) if cmd else "none yet"
    txt["event"] = "%s s, %s: %s" % (num(ev["t"], 2), ACTOR_WORD.get(ev["actor"], ev["actor"]), ev["what"]) if ev else "none so far"
    v = series_value(r, "stability_margin", t)
    txt["margin"] = "%s mm" % num(v) if v is not None else "n/a"
    for b in ("a", "b"):
        ex, fl = series_value(r, "bus_%s_exchange_ms" % b, t), series_value(r, "bus_%s_failed" % b, t)
        txt["bus-" + b] = ("%s ms" % num(ex, 2) if ex is not None else "n/a") + ", " + \
            ("%s failed" % num(fl, 0) if fl is not None else "n/a")
    v = series_value(r, "voltage", t)
    txt["voltage"] = "%s V" % num(v, 2) if v is not None else "n/a"
    v = series_value(r, "power", t)
    txt["power"] = "%s W" % num(v, 1) if v is not None else "n/a"
    for sid in servo_ids(r):
        ld = series_value(r, "servo_%s_load" % sid, t)
        tp = series_value(r, "servo_%s_temperature" % sid, t)
        txt["ld-" + sid] = "%s %%" % num(ld, 0) if ld is not None else "-"
        wid["ld-" + sid] = num(max(0.0, min(100.0, ld)), 0) if ld is not None else "0"
        txt["tp-" + sid] = "%s C" % num(tp, 1) if tp is not None else "-"
    fr = frame if frame is not None else r.frames()[r.frame_index(t)]
    for i, nm in enumerate(r.trace["legs"]):
        txt["ft-" + nm] = "\u25cf on floor" if fr["touch"][i] else "\u25cb in the air"
        if fr.get("sensed") is not None:
            sn = fr["sensed"]
            txt["ft-" + nm] += "; sensed " + ("touch" if sn["touch"][i] else "none") + ("" if sn["trusted"][i] else ", not trusted")
            txt["pr-" + nm] = "%s kPa" % num(max(0.0, sn["kpa"][i]), 1)
            wid["pw-" + nm] = num(100 * max(0.0, min(1.0, sn["kpa"][i] / sn["range"])), 0)
    return txt, wid


def legend_html(r):
    """The legend of the pressure of the feet (a run with senses only): the scale in kPa and what the outlines mean."""
    if not r.has_senses:
        return ""
    end = r.run["senses"]["feet_range_kpa"]
    return ('<div class="legend" aria-label="Legend of the feet"><b>Foot, pressure as sensed</b>'
            '<span class="lscale" aria-hidden="true"></span>'
            '<span class="lticks"><span>0</span><span>%s</span><span>%s kPa</span></span>'
            '<ul><li><i class="lk ring"></i> ring: no touch sensed</li>'
            '<li><i class="lk dis"></i> orange outline: the sensed touch and the floor\'s disagree</li>'
            '<li><i class="lk bad"></i> dashed purple: its sensor is not trusted (its pressure is not believed)</li>'
            '<li><i class="lk full"></i> heavy dark outline: the reading is at the end of the scale</li></ul></div>' % (num(end / 2.0, 0), num(end, 0)))


def views_html(r, t, mode, room, uid=""):
    """The four views at time t (the first instant for the page; another instant for the copy without scripts)."""
    frames = r.frames()
    i = r.frame_index(t)
    F = frames[i]
    names = r.trace["legs"]
    mount = {l["name"]: l["mount"] for l in r.run["robot"]["legs"]}
    far = far_of(mount)
    trail = [(f["pos"][0], f["pos"][1]) for f in frames[:i + 1:2]] or [(F["pos"][0], F["pos"][1])]
    o = []
    for view in proj.VIEWS:
        svg = proj.view_svg(view, F, mode, room, trail, names, far, r.trace.get("max_people", 0),
                            "%s: %s" % (proj.TITLES[view], proj.SUBS[view]), uid)
        cap = "<b>%s</b> <span>%s</span>" % (proj.TITLES[view], proj.SUBS[view])
        o.append('<figure class="fig">%s<figcaption>%s</figcaption></figure>' % (svg, cap))
    return "".join(o)


def readout_cells(r, t):
    txt, wid = readings(r, t)
    legs = r.trace["legs"]
    nums = {l["name"]: l["number"] for l in r.run["robot"]["legs"]}
    rows = []
    for nm in legs:
        n = nums[nm]
        cells = ['<th scope="row">%s</th>' % nm,
                 '<td class="ft"><span data-r="ft-%s">%s</span></td>' % (nm, txt["ft-" + nm])]
        if "pr-" + nm in txt:
            cells.append('<td><span class="bar" aria-hidden="true"><i data-w="pw-%s" style="width:%s%%"></i></span>'
                         '<span class="num" data-r="pr-%s">%s</span></td>' % (nm, wid["pw-" + nm], nm, txt["pr-" + nm]))
        for j in (1, 2, 3):
            sid = "%d" % (n * 10 + j)
            cells.append('<td><span class="bar" aria-hidden="true"><i data-w="ld-%s" style="width:%s%%"></i></span>'
                         '<span class="num" data-r="ld-%s">%s</span><br><span class="num mu" data-r="tp-%s">%s</span></td>'
                         % (sid, wid["ld-" + sid], sid, txt["ld-" + sid], sid, txt["tp-" + sid]))
        rows.append("<tr>%s</tr>" % "".join(cells))
    return txt, rows


def section(r, root_href=""):
    """The whole replay section."""
    D = r.duration
    frames = r.frames()
    room = proj.room_fit(frames)
    txt, rows = readout_cells(r, 0.0)
    o = ['<section class="replay" id="replay" data-replay aria-labelledby="rp-h"><h2 id="rp-h">Replay</h2>',
         '<p class="lead">The run seen again over time, from above, from the side, from the front and oblique, on one clock. '
         'A foot that touches the floor is a full disc, a foot in the air is a ring.%s Without JavaScript the page shows the '
         'first instant%s and the tables.</p>' % (SENSE_HELP if r.has_senses else "", ", and the instant of the first failed check" if r.first_failure_time() is not None else "")]
    o.append('<div class="rp-readbar" aria-live="off">'
             '<span><span class="k">Time</span> <b data-r="time">%s</b></span>'
             '<span><span class="k">State</span> <b data-r="state">%s</b></span>'
             '<span><span class="k">Command</span> <b data-r="command">%s</b></span></div>' % (
                 esc(txt["time"]), esc(txt["state"]), esc(txt["command"])))
    o.append('<div class="rp-layout"><div class="views" data-views>%s</div>' % views_html(r, 0.0, "follow", room))
    o.append('<div class="rp-side">%s<dl class="rp-read">'
             '<div><dt>Stability margin</dt><dd data-r="margin">%s</dd></div>'
             '<div><dt>Voltage</dt><dd data-r="voltage">%s</dd></div>'
             '<div><dt>Power</dt><dd data-r="power">%s</dd></div>'
             '<div><dt>Bus A (exchange, errors)</dt><dd data-r="bus-a">%s</dd></div>'
             '<div><dt>Bus B (exchange, errors)</dt><dd data-r="bus-b">%s</dd></div></dl>' % (
                 legend_html(r), esc(txt["margin"]), esc(txt["voltage"]), esc(txt["power"]), esc(txt["bus-a"]), esc(txt["bus-b"])))
    o.append('<div class="tw"><table class="servos"><caption>Servos: load (bar and %%) and temperature, for each leg</caption>'
             '<thead><tr><th>Leg</th><th>Foot</th>%s<th>Coxa</th><th>Femur</th><th>Tibia</th></tr></thead><tbody>%s</tbody></table></div>'
             % ("<th>Pressure</th>" if r.has_senses else "", "".join(rows)))
    o.append('</div></div>')
    o.append('<div class="rp-bar" data-bar hidden>'
             '<div class="rp-row"><button type="button" data-prev>&lsaquo; event</button>'
             '<button type="button" class="rp-play" data-play>&#9654; Play</button>'
             '<button type="button" data-next>event &rsaquo;</button>'
             '<span class="rp-speeds" role="group" aria-label="Speed">%s</span>'
             '<output class="rp-clock" data-clock>0.00 / %s</output>'
             '<button type="button" data-follow aria-pressed="true" title="From above: follow the body, or stay with the room">'
             'From above: follows the body</button></div>'
             '<input type="range" data-seek min="0" max="%s" step="0.05" value="0" aria-label="Position in the replay, in seconds">'
             '<p class="rp-hint">Keyboard: <kbd>space</kbd> plays and pauses &middot; <kbd>&larr;</kbd> <kbd>&rarr;</kbd> 5 seconds '
             '&middot; <kbd>Shift</kbd> + arrows previous or next event &middot; <kbd>1</kbd>&ndash;<kbd>5</kbd> speed 1x, 2x, 4x, 8x, 16x '
             '&middot; <kbd>f</kbd> follow the body or stay with the room. The replay does not start by itself.</p></div>'
             % ("".join('<button type="button" data-speed="%d" aria-pressed="%s">%dx</button>' % (s, "true" if s == 1 else "false", s)
                        for s in (1, 2, 4, 8, 16)), num(D, 2), num(D, 2)))
    o.append('<div class="rp-now" aria-live="polite"><span class="k">Event of the moment</span> <b data-r="event">%s</b></div>'
             % esc(txt["event"]))
    o.append(events_html(r))
    ft = r.first_failure_time()
    if ft is not None:
        o.append('<noscript><div class="rp-fail"><h3>The instant of the first failed check (%s s)</h3>'
                 '<div class="views">%s</div></div></noscript>' % (num(ft, 2), views_html(r, ft, "follow", room, "f-")))
    o.append('<script type="application/json" id="rp-data">%s</script></section>' % data_json(r))
    return "".join(o)


def events_html(r):
    if not r.run["timeline"]:
        return '<p class="muted">The run has no events.</p>'
    items = []
    for e in r.run["timeline"]:
        items.append('<li data-t="%s" tabindex="0"><time>%s s</time> <span class="who">%s</span> %s <small class="mu">%s</small></li>'
                     % (num(e["t"], 3), num(e["t"], 2), esc(ACTOR_WORD.get(e["actor"], e["actor"])), esc(e["what"]), esc(e["part"])))
    return '<h3 class="evh">Events</h3><ol class="rp-ev" data-ev aria-label="Events of the run">%s</ol>' % "".join(items)
